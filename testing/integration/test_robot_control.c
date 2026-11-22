// Host tests for integrated motion policy: bash tools/test_robot.sh
#include <assert.h>
#include <stdio.h>
#include "robot_config.h"
#include "robot_model.h"
#include "subsystem2/encoder_odometry.h"

static RobotSnapshot healthy(uint32_t now)
{
    RobotSnapshot s = {0};
    s.line = (RobotLine){.timestamp_ms = now, .state = ROBOT_LINE_FOUND};
    s.range = (RobotRange){now, 100, ROBOT_RANGE_CLEAR, 0};
    return s;
}

static RobotDecision step(RobotControl *c, RobotSnapshot *s, uint32_t now)
{
    s->line.timestamp_ms = s->range.timestamp_ms = now;
    return robot_control_step(c, s, now, true);
}

/* Legacy torque checks inspect steering after the observation window. */
static RobotDecision settled_edge(RobotControl *c, RobotSnapshot *s, uint32_t now)
{
    step(c, s, now - ROBOT_IR_JUNCTION_OBSERVE_MS);
    return step(c, s, now);
}

static RobotControl started(void)
{
    RobotControl c = {0};
    RobotSnapshot s = healthy(0);
    for (uint32_t t = 0; t <= ROBOT_START_DWELL_MS; t += 10) step(&c, &s, t);
    assert(c.started);
    return c;
}

static void recovery_dwell(RobotControl *c, RobotSnapshot *s, uint32_t start)
{
    for (uint32_t elapsed = 0; elapsed < ROBOT_SENSOR_RECOVERY_MS; elapsed += 10) {
        RobotDecision d = step(c, s, start + elapsed);
        assert(d.mode == ROBOT_FAULT_STOP && !d.left_duty && !d.right_duty);
    }
    RobotDecision d = step(c, s, start + ROBOT_SENSOR_RECOVERY_MS);
    assert(d.mode == ROBOT_INITIALISING && !d.left_duty && !d.right_duty && !c->latched);
    d = step(c, s, start + ROBOT_SENSOR_RECOVERY_MS + 10);
    assert(d.mode == ROBOT_FOLLOWING && d.left_duty > 0 && d.right_duty > 0);
}

static void test_sensor_recovery(void)
{
    RobotControl c = started();
    RobotSnapshot s = healthy(3000);
    s.range.error = 1;
    assert(step(&c, &s, 3000).mode == ROBOT_FAULT_STOP);
    s = healthy(3010);
    recovery_dwell(&c, &s, 3010);
    assert(c.last_error == 0 && c.turn_ticks == 0);

    /* Recover combined line/range faults, but never while a publisher is
     * still asserting a stop or the path is blocked. */
    c = started();
    s = healthy(3000);
    s.stop_latched = ROBOT_SENSOR_FAULTS;
    for (uint32_t t = 3000; t < 5000; t += 10)
        assert(step(&c, &s, t).mode == ROBOT_FAULT_STOP);
    assert(!c.recovery_pending);
    s.stop_latched = 0;
    s.range.state = ROBOT_RANGE_BLOCKED;
    for (uint32_t t = 5000; t < 7000; t += 10)
        assert(step(&c, &s, t).mode == ROBOT_FAULT_STOP);
    s.range.state = ROBOT_RANGE_CLEAR;
    recovery_dwell(&c, &s, 7000);

    /* A new bad echo, line ambiguity, or a live fault restarts the dwell. */
    c = started();
    c.latched = ROBOT_FAULT_RANGE;
    s = healthy(3000);
    for (uint32_t t = 3000; t < 3500; t += 10) step(&c, &s, t);
    s.range.error = 5;
    assert(step(&c, &s, 3500).mode == ROBOT_FAULT_STOP && !c.recovery_pending);
    s.range.error = 0;
    step(&c, &s, 3510);
    s.line.state = ROBOT_LINE_AMBIGUOUS;
    assert(step(&c, &s, 3520).mode == ROBOT_FAULT_STOP && !c.recovery_pending);
    s.line.state = ROBOT_LINE_FOUND;
    s.faults = ROBOT_FAULT_LINE;
    assert(step(&c, &s, 3530).mode == ROBOT_FAULT_STOP && !c.recovery_pending);
    s.faults = 0;
    recovery_dwell(&c, &s, 3540);

    /* A frozen range sample cannot count as a stream of healthy echoes. */
    c = started();
    c.latched = ROBOT_FAULT_RANGE;
    s = healthy(3000);
    for (uint32_t t = 3000; t < 5000; t += 10) {
        s.line.timestamp_ms = t;
        RobotDecision d = robot_control_step(&c, &s, t, true);
        assert(d.mode == ROBOT_FAULT_STOP && !d.left_duty && !d.right_duty);
    }
    assert(c.latched && !c.recovery_pending);
    recovery_dwell(&c, &s, 5000);

    /* A stalled control loop cannot jump straight over the recovery dwell. */
    c = started();
    c.latched = ROBOT_FAULT_RANGE;
    s = healthy(3000);
    step(&c, &s, 3000);
    step(&c, &s, 3010);
    assert(step(&c, &s, 5000).mode == ROBOT_FAULT_STOP);
    assert(c.recovery_since == 5000);
    recovery_dwell(&c, &s, 5000);

    /* Disabling drive resets recovery rather than rearming in the background. */
    c = started();
    c.latched = ROBOT_FAULT_LINE;
    s = healthy(3000);
    step(&c, &s, 3000);
    assert(robot_control_step(&c, &s, 3010, false).mode == ROBOT_DISARMED);
    assert(!c.recovery_pending && c.latched);
    recovery_dwell(&c, &s, 5000);

    /* Motor/watchdog, system and optional terrain stop history never auto-clears,
     * even if the live fault and the event flag later disappear. */
    const uint8_t permanent[] = {ROBOT_FAULT_MOTOR, ROBOT_FAULT_SYSTEM, ROBOT_FAULT_TERRAIN};
    for (unsigned i = 0; i < sizeof(permanent); ++i) {
        c = started();
        s = healthy(3000);
        s.stop_latched = permanent[i] | ROBOT_FAULT_RANGE;
        assert(step(&c, &s, 3000).mode == ROBOT_FAULT_STOP);
        s.stop_latched = 0;
        for (uint32_t t = 3010; t < 6000; t += 10)
            assert(step(&c, &s, t).mode == ROBOT_FAULT_STOP);
        assert(c.latched & permanent[i]);
    }

    c = started();
    c.latched = ROBOT_FAULT_RANGE;
    s = healthy(UINT32_MAX - 500);
    recovery_dwell(&c, &s, UINT32_MAX - 500);
}

static void assert_junction_stop(RobotDecision d)
{
    assert(d.mode == ROBOT_JUNCTION && !d.left_duty && !d.right_duty && !d.stop_causes);
}

static void test_steering_observation(void)
{
    const uint32_t starts[] = {3000, UINT32_MAX - 100};
    for (unsigned i = 0; i < 2; ++i) {
        for (int sign = -1; sign <= 1; sign += 2) {
            RobotControl c = started();
            uint32_t start = starts[i];
            RobotSnapshot s = healthy(start);
            s.line.error = sign * 150; /* even the weakest correction waits */
            RobotDecision d = step(&c, &s, start);
            assert(d.left_duty == ROBOT_BASE_DUTY && d.right_duty == ROBOT_BASE_DUTY);
            assert(!c.crossing_pending);
            RobotControl bend = c;
            s.line.error = -sign * 1000;
            d = step(&bend, &s, start + ROBOT_IR_JUNCTION_OBSERVE_MS - 1);
            assert(d.left_duty == d.right_duty);
            d = step(&bend, &s, start + ROBOT_IR_JUNCTION_OBSERVE_MS);
            assert(d.left_duty != d.right_duty);
            /* Match occurred between motor ticks, during the observation window. */
            s.line.junction_recent = true;
            c.route.status = (RobotRouteStatus){'A', ROUTE_LEFT, ROUTE_WAIT};
            RobotWheels wheels = {100, 200, true};
            s.line.timestamp_ms = s.range.timestamp_ms = start + 10;
            d = robot_control_with_wheels(&c, &s, start + 10, true, &wheels);
#if ROBOT_ENCODER_FEEDBACK_ENABLE
            assert(d.left_duty == ROBOT_BASE_DUTY && d.right_duty == ROBOT_BASE_DUTY);
            assert(c.route.status.stage == ROUTE_ENTER && c.route.status.action == ROUTE_NONE);
            /* BLOCKED aborts the entry; CLEAR cannot restart it. */
            RobotControl blocked = c;
            s.range.state = ROBOT_RANGE_BLOCKED;
            assert_junction_stop(robot_control_with_wheels(&blocked, &s, start + 12, true, &wheels));
            s.range.state = ROBOT_RANGE_CLEAR;
            assert_junction_stop(robot_control_with_wheels(&blocked, &s, start + 14, true, &wheels));
            /* Repeated detection must not rebase the targets. Stop each wheel
             * at its measured distance, even after the sensors clear the tape. */
            wheels.left += encoder_distance_target_counts(ROBOT_ROUTE_ENTRY_MM, LEFT_ENCODER_COUNTS_PER_REV);
            d = robot_control_with_wheels(&c, &s, start + 18, true, &wheels);
            assert(!d.left_duty && d.right_duty == ROBOT_BASE_DUTY);
            s.line.junction_recent = false;
            wheels.right += encoder_distance_target_counts(ROBOT_ROUTE_ENTRY_MM, RIGHT_ENCODER_COUNTS_PER_REV);
            assert_junction_stop(robot_control_with_wheels(&c, &s, start + 20, true, &wheels));
            assert(c.route.status.stage == ROUTE_DONE);
#else
            assert_junction_stop(d); /* no open-loop guess at entry distance */
            s.line.junction_recent = false;
#endif
            s.line.error = 0;
            assert_junction_stop(step(&c, &s, start + 30));
        }
    }
}

static void test_high_hump_base(void)
{
    RobotControl c = started();
    RobotSnapshot s = healthy(3000);
    uint32_t now = 3000;
    int high = ROBOT_HIGH_HUMP_ENTER_MM;
    s.terrain = (TerrainTelemetry){.timestamp_ms = now, .height_mm = high-1, .peak_mm = high-1,
                                  .state = TERRAIN_ASCENDING, .flags = TERRAIN_VALID};
    assert(step(&c, &s, now).right_duty == ROBOT_BASE_DUTY);
    s.terrain.height_mm = s.terrain.peak_mm = high;
    for (int i = 0; i < 10; ++i) {
        s.terrain.timestamp_ms = now;
        RobotDecision d = step(&c, &s, now);
        assert(d.left_duty == ROBOT_HIGH_HUMP_DUTY && d.right_duty == ROBOT_HIGH_HUMP_DUTY);
        s.terrain.state = TERRAIN_CREST; /* full assist from first detection through the plateau */
        s.terrain.height_mm = high - 1;
        now += 20;
    }
    s.terrain.timestamp_ms = now;
    for (int sign = -1; sign <= 1; sign += 2) {
        RobotControl bend = c;
        bend.junction_probe = true;
        bend.junction_probe_since = now - ROBOT_IR_JUNCTION_OBSERVE_MS;
        s.line.error = sign * ROBOT_STEER_DIRECTION * (ROBOT_SHARP_ERROR - 1);
        RobotDecision d = step(&bend, &s, now);
        int outer = sign > 0 ? d.left_duty : d.right_duty;
        int inner = sign > 0 ? d.right_duty : d.left_duty;
        assert(outer <= 100 && inner > 0 && outer - inner == 2 * ROBOT_STEER_MIN_DUTY);
    }
    s.line.error = 0;
    s.terrain.height_mm = high - ROBOT_HIGH_HUMP_DROP_MM;
    assert(step(&c, &s, now).right_duty == ROBOT_BASE_DUTY);
    s.terrain.height_mm = high;
    assert(step(&c, &s, now+10).right_duty == ROBOT_BASE_DUTY); /* rebound on cleared hump */
    s.terrain.state = TERRAIN_COMPLETE;
    assert(step(&c, &s, now+20).right_duty == ROBOT_BASE_DUTY);
    s.terrain.state = TERRAIN_ASCENDING;
    assert(step(&c, &s, now+30).right_duty == ROBOT_HIGH_HUMP_DUTY);
    s.terrain.state = TERRAIN_DESCENDING;
    assert(step(&c, &s, now+40).right_duty == ROBOT_BASE_DUTY);
    s.range.state = ROBOT_RANGE_BLOCKED;
    RobotDecision d = step(&c, &s, now+50);
    assert(d.mode == ROBOT_OBSTACLE_HOLD && !d.left_duty && !d.right_duty);
}

int main(void)
{
    test_high_hump_base();
    test_steering_observation();
    test_sensor_recovery();
    RobotControl c = {0};
    RobotSnapshot s = healthy(0);
    RobotDecision d = robot_control_step(&c, &s, 0, false);
    assert(d.left_duty == 0 && d.right_duty == 0 && d.mode == ROBOT_DISARMED);

    /* Startup requires a continuous healthy dwell, and never launches blocked. */
    c = (RobotControl){0};
    s.range.state = ROBOT_RANGE_BLOCKED;
    for (uint32_t t = 0; t < 5000; t += 10) assert(step(&c, &s, t).left_duty == 0);
    assert(!c.started && !c.latched);
    s = healthy(0);
    for (uint32_t t = 0; t < ROBOT_START_DWELL_MS; t += 10) assert(step(&c, &s, t).left_duty == 0);
    s.line.state = ROBOT_LINE_LOST;
    step(&c, &s, ROBOT_START_DWELL_MS);
    s.line.state = ROBOT_LINE_FOUND;
    assert(step(&c, &s, ROBOT_START_DWELL_MS + 10).left_duty == 0);
    assert(!c.started);

    c = started();
    s = healthy(3000);
    d = step(&c, &s, 3000);
    assert(d.mode == ROBOT_FOLLOWING && d.left_duty == ROBOT_BASE_DUTY);
    s.line.error = 1000 * ROBOT_STEER_DIRECTION;
    d = settled_edge(&c, &s, 3010);
    assert(d.left_duty > d.right_duty && d.right_duty == ROBOT_SHARP_INNER_DUTY);
    int8_t first_outer = d.left_duty;
    d = step(&c, &s, 3020); /* sustained bend boosts outer wheel further */
    assert(d.left_duty > first_outer && d.right_duty == ROBOT_SHARP_INNER_DUTY);
    s.line.error = -5000 * ROBOT_STEER_DIRECTION; /* clamped steep turn other way */
    d = step(&c, &s, 3030);
    assert(d.right_duty >= ROBOT_SHARP_OUTER_DUTY && d.left_duty == ROBOT_SHARP_INNER_DUTY);

    /* Obstacle holds at zero duty (including during a multi-second servo scan)
     * and resumes automatically once a fresh CLEAR reading arrives. */
    s = healthy(3030);
    s.range.state = ROBOT_RANGE_BLOCKED;
    d = step(&c, &s, 3030);
    assert(d.left_duty == 0 && d.right_duty == 0 && d.mode == ROBOT_OBSTACLE_HOLD && !c.latched);
    s.line.timestamp_ms = 5530; /* range stays at 3030 during servo sweep */
    d = robot_control_step(&c, &s, 5530, true);
    assert(d.left_duty == 0 && d.right_duty == 0 && d.mode == ROBOT_OBSTACLE_HOLD && !c.latched);
    RobotControl stale_clear = c;
    s.range.state = ROBOT_RANGE_CLEAR;
    d = robot_control_step(&stale_clear, &s, 5540, true); /* stale CLEAR faults */
    assert(d.left_duty == 0 && d.mode == ROBOT_FAULT_STOP && (stale_clear.latched & ROBOT_FAULT_RANGE));
    d = step(&c, &s, 5540); /* fresh CLEAR resumes FOLLOWING */
    assert(d.left_duty == ROBOT_BASE_DUTY && d.right_duty == ROBOT_BASE_DUTY && d.mode == ROBOT_FOLLOWING);
    s.stop_latched = ROBOT_FAULT_LINE; /* asserted sensor fault must stop */
    assert(step(&c, &s, 5550).mode == ROBOT_FAULT_STOP);

    /* Short line loss outputs zero; 300 ms latches. */
    c = started();
    s = healthy(3000);
    s.line.state = ROBOT_LINE_LOST;
    d = step(&c, &s, 3000);
    assert(d.left_duty == 0 && d.mode == ROBOT_LINE_WAIT && !c.latched);
    s.line.state = ROBOT_LINE_FOUND;
    assert(step(&c, &s, 3100).left_duty > 0);
    s.line.state = ROBOT_LINE_LOST;
    step(&c, &s, 3200);
    assert(!c.latched);
    d = step(&c, &s, 3200 + ROBOT_LINE_LOSS_MS);
    assert(c.latched & ROBOT_FAULT_LINE);

    /* Stale data, head-on/curved both-black handling, invalid range, external stop, motor fault. */
    c = started();
    s = healthy(3000);
    d = robot_control_step(&c, &s, 3000 + ROBOT_LINE_MAX_AGE_MS + 1, true);
    assert(d.left_duty == 0 && (c.latched & ROBOT_FAULT_LINE));
    c = started();
    s = healthy(3000);
    s.line.state = ROBOT_LINE_AMBIGUOUS;
    s.line.junction_recent = true;
    d = step(&c, &s, 3000);
    assert_junction_stop(d);
    assert_junction_stop(step(&c, &s, 3000 + ROBOT_CROSSING_MAX_MS + 10));
    c = started();
    s.line.state = ROBOT_LINE_FOUND;
    s.line.junction_recent = false;
    s.line.error = -1000; /* left sensor enters curve first */
    d = settled_edge(&c, &s, 3500);
    assert(d.mode == ROBOT_FOLLOWING &&
           (ROBOT_STEER_DIRECTION > 0 ? d.left_duty < d.right_duty : d.left_duty > d.right_duty));
    s.line.state = ROBOT_LINE_AMBIGUOUS; /* confirmed crossbar after one-sided entry */
    s.line.junction_recent = true;
    d = step(&c, &s, 3510);
    assert_junction_stop(d);
    assert(c.last_error == 0 && c.turn_ticks == 0);
    s.line.state = ROBOT_LINE_FOUND;
    s.line.error = 1000;
    d = step(&c, &s, 3515);
    assert_junction_stop(d); /* coasting to an edge must not restart steering */
    /* Even an obstacle scan must not trigger a bypass out of the hold. */
    c = started();
    s = healthy(4000);
    s.line.state = ROBOT_LINE_AMBIGUOUS;
    s.line.junction_recent = true;
    step(&c, &s, 4000);
    s.line.state = ROBOT_LINE_FOUND;
    s.range.state = ROBOT_RANGE_BLOCKED;
    d = step(&c, &s, 4005);
    assert_junction_stop(d);
    c = started();
    s = healthy(3000);
    s.range.distance_cm = 0;
    assert(step(&c, &s, 3000).left_duty == 0 && (c.latched & ROBOT_FAULT_RANGE));
    c = started();
    s = healthy(3000);
    s.range.distance_cm = 511; /* echo beyond range is clear, not missing */
    assert(step(&c, &s, 3000).left_duty > 0);
    s.stop_latched = ROBOT_FAULT_SYSTEM;
    assert(step(&c, &s, 3010).left_duty == 0);
    c = started();
    s = healthy(3000);
    s.faults = ROBOT_FAULT_MOTOR;
    assert(step(&c, &s, 3000).left_duty == 0);

    /* Noncritical: network and terrain faults alone do not stop line following. */
    c = started();
    s = healthy(3000);
    s.faults = ROBOT_FAULT_NETWORK | ROBOT_FAULT_TERRAIN;
    assert(step(&c, &s, 3000).left_duty > 0);

    /* Unsigned timestamp rollover. */
    c = (RobotControl){0};
    s = healthy(UINT32_MAX - 1000);
    for (uint32_t i = 0; i <= ROBOT_START_DWELL_MS / 10; ++i)
        step(&c, &s, UINT32_MAX - 1000 + i * 10);
    assert(c.started);

    /* GP26/GP27 straddle the line. GP28 must never affect steering. */
    const uint16_t white[3] = {500, 500, 500}, black[3] = {3000, 3000, 3000};
    int16_t error;
    for (unsigned barcode = 0; barcode < 3; ++barcode) {
        uint16_t raw[3] = {500, 500, barcode == 0 ? 500 : barcode == 1 ? 3000 : 65535};
        for (unsigned pattern = 0; pattern < 4; ++pattern) {
            raw[0] = (pattern & 1) ? 3000 : 500;
            raw[1] = (pattern & 2) ? 3000 : 500;
            uint8_t state = robot_line_classify(raw, white, black, &error);
            assert(state == (pattern == 3 ? ROBOT_LINE_AMBIGUOUS : ROBOT_LINE_FOUND));
            assert(error == (pattern == 1 ? -1000 : pattern == 2 ? 1000 : 0));
            c = started();
            s = healthy(3000);
            s.line.state = state;
            s.line.junction_recent = pattern == 3; /* steady sensor pattern */
            s.line.error = error;
            d = pattern == 1 || pattern == 2 ? settled_edge(&c, &s, 3000) : step(&c, &s, 3000);
            if (pattern == 0)
                assert(d.left_duty == ROBOT_BASE_DUTY && d.right_duty == ROBOT_BASE_DUTY);
            else if (pattern == 1)
                assert(d.left_duty >= 0 && d.right_duty >= 0 &&
                       (ROBOT_STEER_DIRECTION > 0 ? d.left_duty < d.right_duty : d.left_duty > d.right_duty));
            else if (pattern == 2)
                assert(d.left_duty >= 0 && d.right_duty >= 0 &&
                       (ROBOT_STEER_DIRECTION > 0 ? d.left_duty > d.right_duty : d.left_duty < d.right_duty));
            else assert_junction_stop(d);
        }
    }
    /* Barcode calibration may have no contrast, or even invalid ADC values. */
    uint16_t barcode_white[3] = {500, 500, 65535}, barcode_black[3] = {3000, 3000, 65535};
    uint16_t straight[3] = {500, 500, 65535};
    assert(robot_line_classify(straight, barcode_white, barcode_black, &error)
           == ROBOT_LINE_FOUND && error == 0);
    /* Each steering sensor still rejects zero contrast and invalid ADC codes. */
    for (unsigned i = 0; i < 2; ++i) {
        uint16_t bad_black[3] = {3000, 3000, 3000}, bad_raw[3] = {500, 500, 500};
        bad_black[i] = 500;
        assert(robot_line_classify(straight, white, bad_black, &error) == ROBOT_LINE_FAULT);
        bad_raw[i] = 4096;
        assert(robot_line_classify(bad_raw, white, black, &error) == ROBOT_LINE_FAULT);
        bad_black[i] = 600;
        assert(robot_line_classify(straight, white, bad_black, &error) ==
               (ROBOT_MIN_IR_CONTRAST <= 100 ? ROBOT_LINE_FOUND : ROBOT_LINE_FAULT));
    }
    /* 15% white deadband -> straight; partial edge -> proportional forward arc;
     * junction threshold on both steering sensors -> stop. */
    uint16_t deadband[3] = {874, 500, 0}; /* 374/2500 = 14.9% */
    assert(robot_line_classify(deadband, white, black, &error) == ROBOT_LINE_FOUND && error == 0);
    uint16_t graze_left[3] = {1750, 500, 0}; /* 50% contrast -> -500 */
    assert(robot_line_classify(graze_left, white, black, &error) == ROBOT_LINE_FOUND && error == -500);
    c = started();
    s = healthy(3000);
    s.line.state = ROBOT_LINE_FOUND;
    s.line.error = error;
    d = settled_edge(&c, &s, 3000);
    assert(ROBOT_STEER_DIRECTION > 0
                ? (d.left_duty == 0 && d.right_duty >= ROBOT_SHARP_OUTER_DUTY)
                : (d.right_duty == 0 && d.left_duty >= ROBOT_SHARP_OUTER_DUTY));
    /* Even the smallest edge outside the deadband gets useful torque, on
     * either side; centring releases the correction immediately. */
    for (int sign = -1; sign <= 1; sign += 2) {
        s.line.error = sign * 150;
        d = step(&c, &s, 3010);
        int outer = d.left_duty > d.right_duty ? d.left_duty : d.right_duty;
        int inner = d.left_duty < d.right_duty ? d.left_duty : d.right_duty;
        assert(outer >= ROBOT_BASE_DUTY + ROBOT_STEER_MIN_DUTY);
        assert(inner <= ROBOT_BASE_DUTY - ROBOT_STEER_MIN_DUTY);
    }
    /* Stall regression: no steering error may command a wheel into its dead
     * band (nonzero but below ROBOT_MIN_MOVING_DUTY). A 4% inner wheel did
     * not turn and tripped the encoder stall fault on long gentle curves. */
    for (int e = -1000; e <= 1000; ++e) {
        s.line.error = (int16_t)e;
        d = step(&c, &s, 3010);
        assert(d.left_duty == 0 || d.left_duty >= ROBOT_MIN_MOVING_DUTY);
        assert(d.right_duty == 0 || d.right_duty >= ROBOT_MIN_MOVING_DUTY);
    }
    s.line.error = 0;
    d = step(&c, &s, 3020);
    assert(d.left_duty == ROBOT_BASE_DUTY && d.right_duty == ROBOT_BASE_DUTY);
    uint16_t onset = 500 + (2500 * ROBOT_IR_JUNCTION_LEVEL + 999) / 1000;
    uint16_t both_black_edge[3] = {onset, onset, 0};
    assert(robot_line_classify(both_black_edge, white, black, &error) == ROBOT_LINE_AMBIGUOUS);
    --both_black_edge[1];
    assert(robot_line_classify(both_black_edge, white, black, &error) == ROBOT_LINE_FOUND);
    uint16_t inverted_white[3] = {3000, 3000, 0}, inverted_black[3] = {500, 500, 0};
    uint16_t inverted_left[3] = {500, 3000, 0};
    assert(robot_line_classify(inverted_left, inverted_white, inverted_black, &error)
           == ROBOT_LINE_FOUND && error == -1000);
    /* Both-white observations can complete the startup dwell. */
    c = (RobotControl){0};
    s = healthy(0);
    s.line.state = robot_line_classify(straight, white, black, &s.line.error);
    for (uint32_t t = 0; t <= ROBOT_START_DWELL_MS; t += 10) d = step(&c, &s, t);
    assert(c.started && d.left_duty == ROBOT_BASE_DUTY && d.right_duty == ROBOT_BASE_DUTY);
    puts("All robot integration policy tests passed.");
}
