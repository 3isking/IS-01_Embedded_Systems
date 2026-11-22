#include "subsystem2.h"
#include "../robot_state.h"
#include "../robot_config.h"
#include "../subsystem1/telemetry.h"
#include "../subsystem1/diagnostics.h"
#include "../runtime_stats.h"
#include "drv_encoder.h"
#include "encoder_odometry.h"
#include "motion_test.h"
#include "encoder_motor_control.h"
#include "encoder_snapshot_retry.h"
#include "fault_restart.h"
#include "obstacle_bypass.h"
#include "junction_route.h"

#if ROBOT_MOTION_TEST && !ROBOT_ULTRASONIC_STOP_ENABLE
#error "Powered motion test requires ultrasonic protection"
#endif

#if ROBOT_BYPASS_ENABLE && !ROBOT_MOTION_TEST
static void bypass_report(const ObstacleBypass *b, unsigned attempt)
{
    diagnostic_send(&(RobotDiagnostic){.kind = DIAG_OBSTACLE_BYPASS,
        .data.value = {b->phase, b->why, b->side, b->out_mm, b->pass_mm, (W)attempt}});
}

static BypassInput bypass_input(const RobotSnapshot *s, const EncoderReading *enc, UW now)
{
    bool range_fresh = now - s->range.timestamp_ms <= ROBOT_RANGE_MAX_AGE_MS;
    bool range_fault = s->range.error || !s->range.distance_cm ||
                       s->range.distance_cm > 511 ||
                       s->range.state == ROBOT_RANGE_INIT || s->range.state == ROBOT_RANGE_FAULT;
    bool line_fresh = now - s->line.timestamp_ms <= ROBOT_LINE_MAX_AGE_MS;
    /* Both sensors white reads as FOUND/error 0: that is "not on the line
     * yet". Black on either steering sensor, or both, means line reached. */
    bool line_seen = line_fresh && (s->line.state == ROBOT_LINE_AMBIGUOUS ||
        (s->line.state == ROBOT_LINE_FOUND &&
         (s->line.error >= ROBOT_BYPASS_LINE_ERROR || s->line.error <= -ROBOT_BYPASS_LINE_ERROR)));
    /* A dead line task is a fault even though the bypass ignores the line. */
    bool line_fault = !line_fresh || s->line.state == ROBOT_LINE_FAULT;
    if (ROBOT_STRAIGHT_TEST) { line_seen = false; line_fault = false; }
    return (BypassInput){.left = enc->left_count, .right = enc->right_count,
        .encoder_valid = enc->valid,
        .range_clear = !range_fault && range_fresh && s->range.state == ROBOT_RANGE_CLEAR,
        .range_fault = range_fault, .range_stale = !range_fresh, .line_seen = line_seen,
        .stop_requested = s->stop_latched != 0 || line_fault ||
                          (s->faults & (ROBOT_FAULT_MOTOR | ROBOT_FAULT_SYSTEM))};
}

/* Hand control back to line following with no stale steering/timer state. */
static void bypass_handover(RobotControl *c)
{
    c->obstacle = false;
    c->lost_pending = false;
    c->crossing_pending = false;
    c->junction_probe = false;
    c->probe_saw_black = false;
    c->last_error = 0;
    c->turn_ticks = 0;
}
#endif

void motor_task(INT stacd, void *exinf)
{
    (void)stacd; (void)exinf;
    RobotControl control = {0};
    MotionTest motion_test = {0};
    EncoderMotorControl encoder_control = {0};
    EncoderSnapshotRetry snapshot_retry = {0};
    bool snapshot_timeout_reported = false, encoder_latch_stopped = false;
    UINT last_test_phase = 255, reported_encoder_faults = 0;
    if (ROBOT_MOTION_TEST) {
        gpio_set_pin(ROBOT_CAL_BUTTON_PIN, GPIO_MODE_IN);
        clr_w(GPIO(ROBOT_CAL_BUTTON_PIN), GPIO_PDE);
        set_w(GPIO(ROBOT_CAL_BUTTON_PIN), GPIO_PUE);
    }
    UW last = robot_now_ms(), max_gap = 0, misses = 0;
    bool commanded_motion = false, armed = false;
    uint8_t last_mode = 0xff;
    uint8_t last_route_stage = ROUTE_IDLE; /* JUNCTION: stage log, every build */
    W previous_left = 0, previous_right = 0;
    UW previous_encoder_ms = last, last_encoder_log = last;
    BOOL encoder_previous_valid = FALSE;
#if ROBOT_BYPASS_ENABLE && !ROBOT_MOTION_TEST
    ObstacleBypass bypass = {0};
    uint16_t bypass_seen_count = 0;   /* last scan decision acted on */
    unsigned bypass_failures = 0, bypass_attempt = 0;
    uint8_t bypass_last_phase = BP_IDLE;
    bool bypass_off_line = false;     /* aborted beside the line: no blind following */
#endif
    if (!motor_claim_owner()) {
        robot_request_stop(ROBOT_FAULT_MOTOR);
        tk_ext_tsk();
    }
    robot_set_motor_task(tk_get_tid());
    motor_stop();
    if (!ROBOT_MOTION_TEST) fault_restart_init();
#if !ROBOT_ENCODER_FEEDBACK_ENABLE
    diagnostic_send(&(RobotDiagnostic){.kind = DIAG_ENCODER_BYPASS});
#endif
    for (;;) {
        UW work_start = in_w(TIMER_TIMERAWL);
        runtime_begin(&runtime_motor, work_start, ROBOT_MOTOR_PERIOD_MS * 1000u);
        UW now = robot_now_ms(), gap = now - last;
        last = now;
        if (gap > max_gap) max_gap = gap;
        if (gap > ROBOT_MOTOR_PERIOD_MS + CNF_TIMER_PERIOD) ++misses; /* >1 tick late */
        if (commanded_motion && gap > ROBOT_CONTROL_MAX_GAP_MS)
            robot_request_stop(ROBOT_FAULT_MOTOR);

        EncoderReading enc;
        encoder_read(&enc);
        bool snapshot_busy = ROBOT_ENCODER_FEEDBACK_ENABLE &&
                             enc.read_status == ENCODER_READ_SNAPSHOT_BUSY;
        EncoderSnapshotAction snapshot_action =
            encoder_snapshot_retry(&snapshot_retry, snapshot_busy, now);
        /* Retry on later ticks, never spin or move on unavailable feedback.
         * Stop before any state/diagnostic queue operations on this path. */
        if (snapshot_busy) motor_stop();
        if (enc.left_invalid || enc.right_invalid) {
            for (unsigned wheel = 0; wheel < 2; ++wheel) {
                UW bad = wheel ? enc.right_invalid : enc.left_invalid;
                if (!bad || (reported_encoder_faults & (1u << wheel))) continue;
                EncoderCaptureFault f;
                if (!encoder_capture_fault(wheel, &f)) continue;
                if (diagnostic_send(&(RobotDiagnostic){.kind = DIAG_ENCODER_CAPTURE,
                    .data.value = {(W)wheel, (W)f.timestamp_us, (W)f.previous_phase,
                        (W)f.captured_phase, (W)f.causes, (W)f.edge_bits, f.count_before}}))
                    reported_encoder_faults |= 1u << wheel;
            }
        }
        RobotSnapshot snapshot;
        RobotDecision decision = {0, 0, ROBOT_FAULT_STOP, ROBOT_FAULT_SYSTEM};
        if (snapshot_busy) {
            decision = (RobotDecision){0, 0, ROBOT_FAULT_STOP,
                snapshot_action == ENCODER_SNAPSHOT_TIMEOUT ? ROBOT_FAULT_MOTOR : 0};
            if (snapshot_action == ENCODER_SNAPSHOT_TIMEOUT)
                junction_route_interrupt(&control.route);
            if (snapshot_action == ENCODER_SNAPSHOT_TIMEOUT && !snapshot_timeout_reported) {
                snapshot_timeout_reported = diagnostic_send(&(RobotDiagnostic){
                    .kind = DIAG_ENCODER_FAULT,
                    .data.value = {EM_INVALID, (W)now, (W)enc.valid, (W)enc.read_status,
                        (W)enc.left_invalid, (W)enc.right_invalid,
                        enc.left_count, enc.right_count}});
            }
        } else if (ROBOT_MOTION_TEST) {
            BOOL snapshot_ok = robot_snapshot(&snapshot) == E_OK;
            BOOL clear = snapshot_ok && !robot_scan_active() &&
                now - snapshot.range.timestamp_ms <= ROBOT_RANGE_MAX_AGE_MS &&
                snapshot.range.state == ROBOT_RANGE_CLEAR && snapshot.range.error == 0 &&
                snapshot.range.distance_cm > 0 && snapshot.range.distance_cm <= 511;
            decision = motion_test_step(&motion_test, now, enc.left_count, enc.right_count,
                enc.valid, clear, !snapshot_ok || snapshot.stop_latched != 0,
                gpio_get_val(ROBOT_CAL_BUTTON_PIN) == 0, ROBOT_DRIVE_ENABLE && !APP_TEST);
            if (motion_test.phase != MT_WAIT && !armed) {
                robot_set_armed();
                armed = true;
            }
        } else if (robot_scan_active()) {
            /* Pausing policy avoids treating the deliberately old forward
             * range as a sensor failure during the multi-second servo sweep. */
            decision = (RobotDecision){0, 0, ROBOT_OBSTACLE_HOLD, 0};
            junction_route_interrupt(&control.route);
#if ROBOT_BYPASS_ENABLE && !ROBOT_MOTION_TEST
            if (bypass_active(&bypass)) (void)bypass_abort(&bypass, BP_WHY_STOP);
#endif
        } else if (robot_snapshot(&snapshot) == E_OK) {
            const RobotWheels wheels = {enc.left_count, enc.right_count, enc.valid};
#if ROBOT_BYPASS_ENABLE && !ROBOT_MOTION_TEST
            bool drive = ROBOT_DRIVE_ENABLE && !APP_TEST;
            if (bypass_active(&bypass)) {
                junction_route_interrupt(&control.route);
                BypassInput in = bypass_input(&snapshot, &enc, now);
                decision = drive ? bypass_step(&bypass, &in, now)
                                 : bypass_abort(&bypass, BP_WHY_STOP);
            } else {
                decision = robot_control_with_wheels(&control, &snapshot, now, drive,
                                                      bypass_off_line ? NULL : &wheels);
                /* A fresh LEFT/RIGHT scan decision while held at an obstacle
                 * starts the manoeuvre. Each decision is used at most once;
                 * a decision that cannot be used is logged with the reason. */
                const RobotObstacle *ob = &snapshot.obstacle;
                if (control.route.status.stage != ROUTE_ABORTED &&
                    ob->timestamp_ms && ob->count != bypass_seen_count) {
                    UW age = now - ob->timestamp_ms;
                    BypassGate g = bypass_gate(ob->side, drive, control.started,
                        bypass_failures, age, decision.mode == ROBOT_OBSTACLE_HOLD,
                        enc.valid, snapshot.stop_latched != 0);
                    if (g.action != BP_GATE_WAIT) bypass_seen_count = ob->count;
                    if (g.action == BP_GATE_GO) {
                        ++bypass_attempt;
                        if (bypass_start(&bypass, ob->side, ob->shift_cm, ob->closest_cm,
                                         ob->width_cm, now, enc.left_count, enc.right_count))
                            robot_bypass_set(TRUE);
                        else ++bypass_failures;
                        bypass_report(&bypass, bypass_attempt);
                        bypass_last_phase = bypass.phase;
                    } else if (g.action == BP_GATE_SKIP && g.reason != BP_SKIP_NO_SIDE) {
                        diagnostic_send(&(RobotDiagnostic){.kind = DIAG_BYPASS_SKIP,
                            .data.value = {g.reason, g.stale, ob->count, ob->side,
                                           (W)age, decision.mode, (W)bypass_failures}});
                    }
                }
            }
            if (bypass.phase != bypass_last_phase) {
                bypass_last_phase = bypass.phase;
                bypass_report(&bypass, bypass_attempt);
                if (bypass.phase == BP_DONE || bypass.phase == BP_ABORT) {
                    bypass_handover(&control);
                    if (bypass.phase == BP_DONE) {
                        bypass_failures = 0;
                        bypass_off_line = false; /* ALIGN brought a sensor onto the tape */
                        /* The tape is already located; steer onto it without probing. */
                        control.junction_probe = true;
                        control.probe_saw_black = true;
                        control.junction_probe_since = now - ROBOT_IR_JUNCTION_OBSERVE_MS;
                    } else {
                        ++bypass_failures;
                        /* Aborted beside the line: both sensors white reads as
                         * "centred", so the follower would drive off straight.
                         * Hold until a sensor actually sees the tape. */
                        if (!ROBOT_STRAIGHT_TEST) {
                            bypass_off_line = true;
                            bypass_report(&(ObstacleBypass){.phase = BP_REPORT_OFF_LINE,
                                .side = bypass.side}, bypass_attempt);
                        }
                    }
                    bypass = (ObstacleBypass){0};
                    bypass_last_phase = BP_IDLE;
                    robot_bypass_set(FALSE);
                }
            }
            if (bypass_off_line && !bypass_active(&bypass)) {
                BypassInput li = bypass_input(&snapshot, &enc, now);
                if (li.line_seen) {
                    bypass_off_line = false;
                    bypass_handover(&control);
                    bypass_report(&(ObstacleBypass){.phase = BP_REPORT_LINE_BACK},
                                  bypass_attempt);
                } else if (decision.left_duty || decision.right_duty) {
                    /* Obstacle holds, faults and new scans still apply;
                     * only "follow" motion is withheld while off the line. */
                    decision = (RobotDecision){0, 0, ROBOT_LINE_WAIT, 0};
                }
            }
            /* Back on the line with a clear path: earlier failures were a
             * different obstacle. Never stay disabled for the whole run. */
            if (decision.mode == ROBOT_FOLLOWING && !bypass_active(&bypass))
                bypass_failures = 0;
#else
            decision = robot_control_with_wheels(&control, &snapshot, now,
                                                  ROBOT_DRIVE_ENABLE && !APP_TEST, &wheels);
#endif
        } else {
            junction_route_interrupt(&control.route);
        }
        if (!snapshot_busy && !ROBOT_MOTION_TEST && ROBOT_ENCODER_FEEDBACK_ENABLE) {
            decision = encoder_motor_apply(&encoder_control, decision, now,
                                            enc.left_count, enc.right_count, enc.valid);
            if (encoder_control.fault) {
                diagnostic_send(&(RobotDiagnostic){.kind = DIAG_ENCODER_FAULT,
                    .data.value = {(W)encoder_control.fault, (W)now, (W)enc.valid,
                        (W)enc.read_status, (W)enc.left_invalid, (W)enc.right_invalid,
                        enc.left_count, enc.right_count}});
            }
        }
        if (ROBOT_ENCODER_FEEDBACK_ENABLE &&
            (decision.left_duty || decision.right_duty) && !enc.valid) {
            /* Required in feedback/motion-test mode. Explicit open-loop
             * bypass skips ONLY encoder-derived actuation constraints. */
            decision = (RobotDecision){0, 0, ROBOT_FAULT_STOP, ROBOT_FAULT_MOTOR};
        }
        if (ROBOT_ENCODER_FEEDBACK_ENABLE && !ROBOT_MOTION_TEST && armed &&
            (enc.left_invalid || enc.right_invalid) && !encoder_latch_stopped) {
            /* A latched encoder never clears without a reboot. The fault used
             * to be raised only when a wheel was next commanded, so a latch
             * during a bypass or an obstacle hold (zero duty) left the robot
             * stopped for good with nothing for automatic recovery to act on.
             * Latch the motor fault now: fault_restart reboots as usual. */
            encoder_latch_stopped = true;
            decision = (RobotDecision){0, 0, ROBOT_FAULT_STOP, ROBOT_FAULT_MOTOR};
            if (!encoder_control.fault)
                diagnostic_send(&(RobotDiagnostic){.kind = DIAG_ENCODER_FAULT,
                    .data.value = {EM_INVALID, (W)now, (W)enc.valid, (W)enc.read_status,
                        (W)enc.left_invalid, (W)enc.right_invalid,
                        enc.left_count, enc.right_count}});
        }
        /* Sensor history belongs to control.latched and its recovery dwell.
         * Do not reassert withdrawn sensor flags every stopped cycle. */
        UB permanent = decision.stop_causes & (UB)~ROBOT_SENSOR_FAULTS;
        if (permanent) {
            junction_route_interrupt(&control.route);
            robot_request_stop(permanent);
        }
        if (control.started && !armed) {
            robot_set_armed();
            armed = true;
        }
        if (decision.mode != last_mode) {
            telem_log(TELEM_SRC_NAV, TELEM_EVT_STATE, decision.mode);
            last_mode = decision.mode;
        }
        if (decision.left_duty || decision.right_duty) {
            /* A second stop check closes most of the snapshot -> PWM window
             * without re-locking Mstate or blaming motor control for sensor stops. */
            UB stop = robot_stop_latched();
            if (stop) {
                motor_stop();
                junction_route_interrupt(&control.route);
                decision = (RobotDecision){0, 0, ROBOT_FAULT_STOP, stop};
            } else if (robot_scan_active() || (robot_range_blocked()
#if ROBOT_BYPASS_ENABLE && !ROBOT_MOTION_TEST
                       /* in-place pivots may see the obstacle beside the car */
                       && !bypass_pivoting(&bypass)
#endif
                       )) {
                motor_stop();
                junction_route_interrupt(&control.route);
                decision = (RobotDecision){0, 0, ROBOT_OBSTACLE_HOLD, 0};
            } else if (!motor_run_for(decision.left_duty, decision.right_duty,
                                      ROBOT_CONTROL_MAX_GAP_MS)) {
                motor_stop();
                junction_route_interrupt(&control.route);
                robot_request_stop(ROBOT_FAULT_MOTOR);
                decision = (RobotDecision){0, 0, ROBOT_FAULT_STOP, ROBOT_FAULT_MOTOR};
            }
        } else motor_stop();
        /* Announce only an admitted U-turn pivot, not entry, wiggle or following.
         * The final stop/scan/blocked interlock above remains unconditional for junctions. */
        robot_uturn_pivot_set(junction_uturn_pivot(&control.route));
        /* Log every stage change (incl. ABORTED) so a stuck manoeuvre shows
         * which check gave up. Stage changes are rare: a few per junction. */
        if (control.route.status.stage != last_route_stage) {
            last_route_stage = control.route.status.stage;
            diagnostic_send(&(RobotDiagnostic){.kind = DIAG_JUNCTION_PHASE,
                .data.value = {last_route_stage, control.route.status.action, decision.mode,
                               decision.left_duty, decision.right_duty, enc.valid}});
        }
        if (ROBOT_MOTION_TEST && motion_test.phase != last_test_phase) {
            diagnostic_send(&(RobotDiagnostic){.kind = DIAG_MOTION_PHASE,
                .data.value = {motion_test.phase, motion_test.reason,
                               motion_test.progress[0], motion_test.progress[1]}});
            last_test_phase = motion_test.phase;
        }
        commanded_motion = decision.left_duty || decision.right_duty;
        if (ROBOT_ENCODER_FEEDBACK_ENABLE && !commanded_motion)
            encoder_motor_reset(&encoder_control);
        RobotMotor motor = {.timestamp_ms = now,
            .left_duty = decision.left_duty, .right_duty = decision.right_duty,
            .route = control.route.status};
        /* Busy/not-ready reads contain placeholders. Retain the last valid
         * count values for display, explicitly marked unmeasured below. */
        bool counters_available = enc.valid || enc.read_status == ENCODER_READ_CAPTURE_INVALID;
        motor.left_count = counters_available ? enc.left_count : previous_left;
        motor.right_count = counters_available ? enc.right_count : previous_right;
        motor.left_encoder_invalid = enc.left_invalid;
        motor.right_encoder_invalid = enc.right_invalid;
        motor.measured_valid = enc.valid;
        if (enc.valid) {
            motor.distance_mm = encoder_centre_mm(enc.left_count, enc.right_count);
            motor.heading_mdeg = encoder_heading_mdeg(enc.left_count, enc.right_count);
            UW elapsed = now - previous_encoder_ms;
            if (encoder_previous_valid && elapsed) {
                W dl = (W)((UW)enc.left_count - (UW)previous_left);
                W dr = (W)((UW)enc.right_count - (UW)previous_right);
                int64_t speed = (encoder_travel_um(dl, LEFT_ENCODER_COUNTS_PER_REV) +
                                 encoder_travel_um(dr, RIGHT_ENCODER_COUNTS_PER_REV)) /
                                ((int64_t)elapsed * 2); /* um/ms = mm/s */
                if (speed > 32767) speed = 32767;
                if (speed < -32768) speed = -32768;
                motor.speed_mm_s = (int16_t)speed;
            }
        }
        if (enc.valid) {
            previous_left = enc.left_count; previous_right = enc.right_count;
            previous_encoder_ms = now;
        }
        /* Do not compute speed across an unavailable/invalid sample. */
        encoder_previous_valid = enc.valid;
        if (now - last_encoder_log >= 1000) {
            last_encoder_log = now;
            if (ROBOT_MOTION_TEST && motion_test.phase == MT_WAIT) {
                diagnostic_send(&(RobotDiagnostic){.kind = DIAG_MOTION_WAIT,
                    .data.value = {(W)motion_forward_target(0), (W)motion_forward_target(1),
                                   (W)motion_turn_target(0), (W)motion_turn_target(1)}});
            }
            diagnostic_send(&(RobotDiagnostic){.kind = DIAG_ODO,
                .data.value = {motor.left_count, motor.right_count, motor.distance_mm,
                    motor.speed_mm_s, motor.heading_mdeg, motor.measured_valid,
                    (W)enc.left_invalid, (W)enc.right_invalid,
                    (W)enc.left_glitches, (W)enc.right_glitches}});
        }
        (void)robot_publish_motor(&motor, decision.mode, max_gap, misses);
        if (!ROBOT_MOTION_TEST) {
            /* Only actual latched fault stops can be acknowledged. A transient
             * encoder retry, line wait or obstacle hold cannot restart us. */
            fault_restart_poll(decision.mode == ROBOT_FAULT_STOP &&
                !decision.left_duty && !decision.right_duty &&
                robot_stop_latched() != 0 && !robot_scan_active(),
                commanded_motion);
        }
        runtime_end(&runtime_motor, work_start, in_w(TIMER_TIMERAWL));
        robot_wait_period(now, ROBOT_MOTOR_PERIOD_MS, TRUE);
    }
}
