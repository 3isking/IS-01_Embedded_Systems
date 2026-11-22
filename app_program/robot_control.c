#include "robot_model.h"
#include "robot_config.h"
#include "subsystem2/junction_route.h"
#include <stddef.h>

_Static_assert(ROBOT_BASE_DUTY > 0 && ROBOT_SHARP_OUTER_DUTY > ROBOT_BASE_DUTY &&
               ROBOT_SHARP_OUTER_DUTY + ROBOT_SHARP_BOOST_MAX <= 100 &&
               ROBOT_SHARP_INNER_DUTY >= 0 &&
               ROBOT_SHARP_INNER_DUTY < ROBOT_SHARP_OUTER_DUTY,
               "Invalid forward/steep-turn duty bounds");
_Static_assert(ROBOT_STEER_MIN_DUTY > 0 &&
               ROBOT_STEER_MIN_DUTY <= ROBOT_STEER_DUTY &&
               ROBOT_BASE_DUTY + ROBOT_STEER_DUTY <= 100,
               "Invalid edge correction duty bounds");
_Static_assert(ROBOT_HIGH_HUMP_DROP_MM > 0 && ROBOT_HIGH_HUMP_DROP_MM < ROBOT_HIGH_HUMP_ENTER_MM &&
               ROBOT_HIGH_HUMP_ENTER_MM <= 255 && ROBOT_HIGH_HUMP_DUTY > ROBOT_BASE_DUTY &&
               ROBOT_HIGH_HUMP_DUTY <= 100,
               "Invalid high hump assist");
_Static_assert(ROBOT_STEER_DIRECTION == 1 || ROBOT_STEER_DIRECTION == -1,
               "ROBOT_STEER_DIRECTION must be +1 or -1");
_Static_assert(ROBOT_MIN_MOVING_DUTY > 0 && ROBOT_MIN_MOVING_DUTY <= ROBOT_BASE_DUTY,
               "Base duty must be able to move a wheel");
_Static_assert(ROBOT_IR_FIRST_BLACK_GRACE_MS > 0 &&
               ROBOT_IR_FIRST_BLACK_GRACE_MS <= ROBOT_IR_JUNCTION_OBSERVE_MS,
               "First-black grace must fit in the observation window");
_Static_assert(ROBOT_IR_JUNCTION_LEVEL > 150 && ROBOT_IR_JUNCTION_LEVEL <= 1000,
               "Junction threshold must be above the steering deadband");

/* Never command a wheel into its dead band: it would not turn, and the
 * encoder stall check would treat that as a motor fault. */
static int moving_duty(int duty)
{
    return duty < ROBOT_MIN_MOVING_DUTY ? 0 : duty;
}

static bool hump_eligible(RobotControl *c, const TerrainTelemetry *t, uint32_t now)
{
    if ((t->flags & (TERRAIN_VALID | TERRAIN_SIMULATED)) != TERRAIN_VALID || t->faults ||
        now - t->timestamp_ms > 100u) return false;
    if (t->state == TERRAIN_LEVEL || t->state == TERRAIN_COMPLETE) c->hump_descended = false;
    else if (t->state == TERRAIN_DESCENDING || (t->peak_mm >= ROBOT_HIGH_HUMP_ENTER_MM &&
             t->peak_mm - (int)t->height_mm >= ROBOT_HIGH_HUMP_DROP_MM)) c->hump_descended = true;
    return !c->hump_descended && (t->state == TERRAIN_ASCENDING || t->state == TERRAIN_CREST) &&
           (c->hump_high || t->height_mm >= ROBOT_HIGH_HUMP_ENTER_MM);
}

static RobotDecision stopped(uint8_t mode, uint8_t causes)
{
    return (RobotDecision){.mode = mode, .stop_causes = causes};
}

RobotDecision robot_control_step(RobotControl *c, const RobotSnapshot *s,
                                uint32_t now, bool enabled)
{
    return robot_control_with_wheels(c, s, now, enabled, NULL);
}

RobotDecision robot_control_with_wheels(RobotControl *c, const RobotSnapshot *s,
                                       uint32_t now, bool enabled, const RobotWheels *wheels)
{
#if !ROBOT_JUNCTION_AVAILABLE
    (void)wheels;
#endif
#if ROBOT_STRAIGHT_TEST
    /* Explicit no-line bench mode. No line task is running: ignore only its
     * inputs, retaining all range, motor and system safety checks below. */
    RobotSnapshot straight = *s;
    straight.line = (RobotLine){.timestamp_ms = now, .state = ROBOT_LINE_FOUND,
                                .error = 0};
    straight.stop_latched &= (uint8_t)~ROBOT_FAULT_LINE;
    straight.faults &= (uint8_t)~ROBOT_FAULT_LINE;
    c->latched &= (uint8_t)~ROBOT_FAULT_LINE;
    s = &straight;
#endif
#if !ROBOT_ULTRASONIC_STOP_ENABLE
    /* Policy-only bypass: keep real range data/faults in RobotState and
     * telemetry. Mask ONLY range inputs here, including prior range history;
     * line recovery must not wait for an intentionally bypassed sensor. */
    RobotSnapshot without_range = *s;
    without_range.range = (RobotRange){now, 511, ROBOT_RANGE_CLEAR, 0};
    without_range.stop_latched &= (uint8_t)~ROBOT_FAULT_RANGE;
    without_range.faults &= (uint8_t)~ROBOT_FAULT_RANGE;
    s = &without_range;
    c->latched &= (uint8_t)~ROBOT_FAULT_RANGE;
#endif
    c->hump_high = hump_eligible(c, &s->terrain, now);
    const int base = c->hump_high ? ROBOT_HIGH_HUMP_DUTY : ROBOT_BASE_DUTY;
    c->latched |= s->stop_latched;
    c->latched |= s->faults & (ROBOT_FAULT_MOTOR | ROBOT_FAULT_SYSTEM);
    if (c->latched & ~ROBOT_SENSOR_FAULTS) {
        c->recovery_pending = false;
        junction_route_interrupt(&c->route);
        return stopped(ROBOT_FAULT_STOP, c->latched);
    }
    if (!enabled) {
        c->recovery_pending = false;
        junction_route_interrupt(&c->route);
        return stopped(ROBOT_DISARMED, 0);
    }

    bool line_fresh = now - s->line.timestamp_ms <= ROBOT_LINE_MAX_AGE_MS;
    bool range_fresh = now - s->range.timestamp_ms <= ROBOT_RANGE_MAX_AGE_MS;
    bool range_ok = s->range.error == 0 &&
                    s->range.distance_cm > 0 && s->range.distance_cm <= 511 &&
                    s->range.state != ROBOT_RANGE_INIT &&
                    s->range.state != ROBOT_RANGE_FAULT;
    bool range_valid = range_fresh && range_ok;
    bool range_blocked = range_ok && s->range.state == ROBOT_RANGE_BLOCKED;
    bool line_valid = line_fresh && s->line.state == ROBOT_LINE_FOUND;
    bool line_both_black = line_fresh && s->line.state == ROBOT_LINE_AMBIGUOUS;
    /* A raw both-black snapshot alone is not confirmation. Only the IR task
     * sees consecutive ADC samples (a motor tick may reuse the same one). */
    bool junction_seen = (line_valid || line_both_black) && s->line.junction_recent;

    if (c->latched) {
        /* Only sensor faults may auto-recover. Publishers withdraw their
         * sensor stop bits on a healthy update; local history remains latched
         * here until BOTH sensors stay healthy. A frozen snapshot, blocked
         * path, disabled drive or interrupted control loop cannot re-arm. */
        bool healthy = line_valid && !junction_seen && range_valid &&
                       s->range.state == ROBOT_RANGE_CLEAR &&
                       !(s->faults & ROBOT_SENSOR_FAULTS) &&
                       !(s->stop_latched & ROBOT_SENSOR_FAULTS);
        if (!healthy) {
            c->recovery_pending = false;
        } else if (!c->recovery_pending ||
                   now - c->recovery_checked > ROBOT_CONTROL_MAX_GAP_MS) {
            c->recovery_pending = true;
            c->recovery_since = now;
            c->recovery_range_timestamp = s->range.timestamp_ms;
            c->recovery_samples = 1;
        } else {
            if (c->recovery_range_timestamp != s->range.timestamp_ms) {
                c->recovery_range_timestamp = s->range.timestamp_ms;
                if (c->recovery_samples < ROBOT_SENSOR_RECOVERY_SAMPLES)
                    ++c->recovery_samples;
            }
            if (now - c->recovery_since >= ROBOT_SENSOR_RECOVERY_MS &&
                c->recovery_samples >= ROBOT_SENSOR_RECOVERY_SAMPLES) {
                c->latched = 0;
                c->recovery_pending = false;
                c->ready_pending = false;
                c->lost_pending = false;
                c->obstacle = false;
                c->last_error = 0;
                c->turn_ticks = 0;
                /* Keep this cycle stopped; next cycle rechecks all inputs. */
                return stopped(ROBOT_INITIALISING, 0);
            }
        }
        c->recovery_checked = now;
        junction_route_interrupt(&c->route);
        return stopped(ROBOT_FAULT_STOP, c->latched);
    }

    if (!c->started) {
        /* No launch on stale data, a junction, failed calibration or a blocked
         * path. WiFi and unavailable terrain odometry do not authorize motion. */
        bool ready = line_valid && !junction_seen && range_valid && s->range.state == ROBOT_RANGE_CLEAR &&
                     !(s->faults & (ROBOT_FAULT_MOTOR | ROBOT_FAULT_SYSTEM));
        if (!ready) c->ready_pending = false;
        else if (!c->ready_pending) {
            c->ready_pending = true;
            c->ready_since = now;
        } else if (now - c->ready_since >= ROBOT_START_DWELL_MS) c->started = true;
        if (!c->started) {
            junction_route_interrupt(&c->route);
            return stopped(ROBOT_INITIALISING, 0);
        }
    }

    /* A stale BLOCKED sample still holds at zero duty; only fresh CLEAR
     * data can permit motion. Stale CLEAR instead enters sensor recovery. */
    if (!range_valid && !range_blocked) c->latched |= ROBOT_FAULT_RANGE;
    if (!line_fresh || s->line.state == ROBOT_LINE_INIT ||
        s->line.state == ROBOT_LINE_FAULT)
        c->latched |= ROBOT_FAULT_LINE;
#if ROBOT_MAX_HUMP_MM > 0
    if ((s->terrain.flags & TERRAIN_VALID) &&
        !(s->terrain.flags & TERRAIN_SIMULATED) &&
        now - s->terrain.timestamp_ms <= 100 &&
        s->terrain.height_mm >= ROBOT_MAX_HUMP_MM)
        c->latched |= ROBOT_FAULT_TERRAIN;
#endif
    if (!line_valid && !line_both_black) {
        if (!c->lost_pending) { c->lost_pending = true; c->lost_since = now; }
        if (now - c->lost_since >= ROBOT_LINE_LOSS_MS) c->latched |= ROBOT_FAULT_LINE;
    } else c->lost_pending = false;

    if (c->latched) {
        junction_route_interrupt(&c->route);
        return stopped(ROBOT_FAULT_STOP, c->latched);
    }
#if ROBOT_JUNCTION_STOP_ONLY
    /* Measure from the first detection only, even if the IR task keeps the
     * match asserted or the sensors clear the crossbar during the advance. */
    if (junction_seen && !c->junction_hold) {
        c->junction_hold = true;
        c->last_error = 0;
        c->turn_ticks = 0;
        c->junction_probe = false;
        c->route.status = (RobotRouteStatus){.stage = ROUTE_ABORTED}; /* discard queued turns */
        if (ROBOT_ENCODER_FEEDBACK_ENABLE && wheels && wheels->valid)
            junction_start_entry(&c->route, wheels, now, ROBOT_ROUTE_ENTRY_MM);
    }
    if (c->junction_hold) {
        if (c->route.status.stage == ROUTE_ENTER) {
            if (!range_valid || s->range.state != ROBOT_RANGE_CLEAR ||
                (!line_valid && !line_both_black) || !wheels || !wheels->valid) {
                junction_route_interrupt(&c->route);
            } else {
                RobotDecision entry = junction_wheel_step(&c->route, wheels, now);
                if (c->route.status.stage == ROUTE_ENTER && !entry.left_duty && !entry.right_duty)
                    c->route.status.stage = ROUTE_DONE;
                return entry;
            }
        }
        return stopped(ROBOT_JUNCTION, 0); /* completed or interrupted: no turn or restart */
    }
#endif
    /* PIVOT is a healthy off-axis echo, never a forward all-clear. Only
     * rotation or stationary post-turn settling may use it. */
    bool pivot_echo = range_valid && s->range.state == ROBOT_RANGE_PIVOT &&
        (junction_uturn_pivot(&c->route) ||
         (c->route.status.action == ROUTE_AROUND && c->route.status.stage == ROUTE_SETTLE_EXIT));
    if (s->range.state != ROBOT_RANGE_CLEAR && !pivot_echo) {
        c->obstacle = true;
        junction_route_interrupt(&c->route);
        return stopped(ROBOT_OBSTACLE_HOLD, 0);
    }
    c->obstacle = false;
    /* A fast IR match takes priority over a steering correction, even if
     * the current raw sample has already cleared the marker. */
    /* White while entering or pivoting isn't a new approach. Rearm only
     * after the manoeuvre, on a centred sample clear of the old crossbar. */
    if (!junction_route_active(&c->route) && line_valid && !junction_seen && s->line.error == 0)
        c->crossing_pending = false;
    bool new_junction = junction_seen && !c->crossing_pending;
    if (new_junction) {
        c->junction_probe = false;
        c->crossing_pending = true;
        c->crossing_since = now;
    }
#if ROBOT_JUNCTION_AVAILABLE
    RobotDecision route_decision;
    if (junction_route_step(c, &s->line, &s->range, wheels, now, new_junction, &route_decision))
        return route_decision;
#endif
    int16_t prev_error = c->last_error;
    int steer_error = s->line.error;
    /* On wiggle handoff use the live return-line edge, even if the fast IR
     * task still retains a two-sensor match from crossing the same tape. */
    bool return_edge = c->crossing_pending && c->route.status.stage == ROUTE_DONE &&
        junction_uses_ir_snap(c->route.status.action) && now - c->crossing_since < ROBOT_IR_JUNCTION_HOLD_MS &&
        line_valid && (s->line.black_mask == 1 || s->line.black_mask == 2) && steer_error;
    if (junction_seen && !return_edge) {
        /* A crossbar often reaches one sensor first. Never carry that brief
         * turn into both-black: prefer straight through the junction. Bound
         * blind travel on a wide marking and require it to clear to retry. */
        c->last_error = 0;
        c->turn_ticks = 0;
        if (now - c->crossing_since >= ROBOT_CROSSING_MAX_MS)
            return stopped(ROBOT_LINE_WAIT, 0);
        return (RobotDecision){ROBOT_BASE_DUTY, ROBOT_BASE_DUTY, ROBOT_FOLLOWING, 0};
    } else if (!line_valid) {
        /* During a short line gap apply zero output, not blind forward motion. */
        return stopped(ROBOT_LINE_WAIT, 0);
    } else {
        c->last_error = s->line.error;
    }
    if (prev_error != 0 && ((steer_error < 0) != (prev_error < 0)))
        c->turn_ticks = 0;
    int signed_steer = steer_error * ROBOT_STEER_DIRECTION;
    int mag = signed_steer < 0 ? -signed_steer : signed_steer;
    if (!c->crossing_pending) {
        if (!c->junction_probe && mag) {
            c->junction_probe = true;
            c->junction_probe_since = now;
            c->probe_saw_black = false;
        }
        if (!mag) c->probe_saw_black = false;
        else if (!c->probe_saw_black && (s->line.black_mask == 1 || s->line.black_mask == 2)) {
            /* A weak graze can use up the observation window before either IR
             * reaches black. Leave at least one short grace at that threshold;
             * a persistent edge or a side swap must not restart the clock. */
            uint32_t max_elapsed = ROBOT_IR_JUNCTION_OBSERVE_MS - ROBOT_IR_FIRST_BLACK_GRACE_MS;
            if (now - c->junction_probe_since > max_elapsed)
                c->junction_probe_since = now - max_elapsed;
            c->probe_saw_black = true;
        }
        /* Just reacquired the return line: correct the first drift now rather
         * than running straight through it for the junction observation time. */
        if (mag && c->route.status.stage == ROUTE_DONE && junction_uses_ir_snap(c->route.status.action) &&
            now - c->crossing_since < ROBOT_IR_JUNCTION_OBSERVE_MS) {
            c->junction_probe = true;
            c->junction_probe_since = now - ROBOT_IR_JUNCTION_OBSERVE_MS;
        }
        if (c->junction_probe && now - c->junction_probe_since < ROBOT_IR_JUNCTION_OBSERVE_MS) {
            c->turn_ticks = 0;
            return (RobotDecision){base, base, ROBOT_FOLLOWING, 0};
        }
        if (!mag) c->junction_probe = false;
    }
    if (mag == 0) {
        c->turn_ticks = 0;
        return (RobotDecision){base, base, ROBOT_FOLLOWING, 0};
    }
    int outer, inner;
    if (mag >= ROBOT_SHARP_ERROR) {
        /* Steep bend: drop inner wheel to 0% so the car pivots tightly without
         * overshooting across the tape, and ramp outer wheel torque if sustained. */
        if (c->turn_ticks < ROBOT_SHARP_BOOST_MAX) ++c->turn_ticks;
        outer = ROBOT_SHARP_OUTER_DUTY + c->turn_ticks;
        inner = ROBOT_SHARP_INNER_DUTY;
    } else {
        c->turn_ticks = 0;
        int correction = mag * ROBOT_STEER_DUTY / 1000;
        if (correction < ROBOT_STEER_MIN_DUTY) correction = ROBOT_STEER_MIN_DUTY;
        /* Leave room for steering at high hump duty. Shift both commands
         * down together rather than clipping away the steering difference. */
        int steer_base = base > 100 - correction ? 100 - correction : base;
        outer = steer_base + correction;
        inner = steer_base - correction;
        if (inner < 0) inner = 0;
    }
    inner = moving_duty(inner);
    return (RobotDecision){signed_steer > 0 ? outer : inner,
                           signed_steer > 0 ? inner : outer, ROBOT_FOLLOWING, 0};
}

uint8_t robot_line_classify(const uint16_t raw[3], const uint16_t white[3],
                            const uint16_t black[3], int16_t *error)
{
    return robot_line_classify_mask(raw, white, black, error, NULL);
}

uint8_t robot_line_classify_mask(const uint16_t raw[3], const uint16_t white[3],
                                 const uint16_t black[3], int16_t *error, uint8_t *black_mask)
{
    /* GP28 (index 2) is barcode-only. GP26/GP27 straddle the black line:
     * both white = straight; black on either side = steer toward that side.
     * This layout cannot distinguish a centred line from a completely lost
     * line when both sensors see white. FOUND means a usable steering state. */
    int value[2] = {0};
    *error = 0;
    if (black_mask) *black_mask = 0;
    for (unsigned i = 0; i < 2; ++i) {
        int contrast = (int)black[i] - white[i];
        if (raw[i] > 4095 || white[i] > 4095 || black[i] > 4095 ||
            (contrast > -ROBOT_MIN_IR_CONTRAST && contrast < ROBOT_MIN_IR_CONTRAST))
            return ROBOT_LINE_FAULT;
        int delta = (int)raw[i] - white[i];
        if (contrast < 0) { contrast = -contrast; delta = -delta; }
        /* Values outside calibration clamp to an endpoint anyway. Avoid the
         * division on these common all-white/all-black samples, retaining
         * exact integer truncation for every intermediate steering value. */
        if (delta <= 0) value[i] = 0;
        else if (delta >= contrast) value[i] = 1000;
        else value[i] = delta * 1000 / contrast;
    }
    bool left_black = value[0] >= ROBOT_IR_JUNCTION_LEVEL;
    bool right_black = value[1] >= ROBOT_IR_JUNCTION_LEVEL;
    if (black_mask) *black_mask = left_black | (right_black << 1);
    if (left_black && right_black)
        return ROBOT_LINE_AMBIGUOUS; /* junction/wide marking: bounded crossing */
    /* Proportional steering above a 15% white deadband so edge grazing curves
     * smoothly forward instead of snapping only at full black. */
    int left = value[0] >= 150 ? value[0] : 0;
    int right = value[1] >= 150 ? value[1] : 0;
    *error = (int16_t)(right - left);
    return ROBOT_LINE_FOUND;
}
