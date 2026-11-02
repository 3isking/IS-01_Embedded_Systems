#include "subsystem2.h"
#include "../robot_state.h"
#include "../robot_config.h"
#include "../subsystem1/telemetry.h"

void motor_task(INT stacd, void *exinf)
{
    (void)stacd; (void)exinf;
    RobotControl control = {0};
    UW last = robot_now_ms(), max_gap = 0, misses = 0;
    bool commanded_motion = false, armed = false;
    uint8_t last_mode = 0xff;
    if (!motor_claim_owner()) {
        robot_request_stop(ROBOT_FAULT_MOTOR);
        tk_ext_tsk();
    }
    robot_set_motor_task(tk_get_tid());
    motor_stop();
    for (;;) {
        UW now = robot_now_ms(), gap = now - last;
        last = now;
        if (gap > max_gap) max_gap = gap;
        if (gap > ROBOT_MOTOR_PERIOD_MS + CNF_TIMER_PERIOD) ++misses; /* >1 tick late */
        if (commanded_motion && gap > ROBOT_CONTROL_MAX_GAP_MS)
            robot_request_stop(ROBOT_FAULT_MOTOR);

        RobotSnapshot snapshot;
        RobotDecision decision = {0, 0, ROBOT_FAULT_STOP, ROBOT_FAULT_SYSTEM};
        if (robot_scan_active()) {
            /* Pausing policy avoids treating the deliberately old forward
             * range as a sensor failure during the multi-second servo sweep. */
            decision = (RobotDecision){0, 0, ROBOT_OBSTACLE_HOLD, 0};
        } else if (robot_snapshot(&snapshot) == E_OK) {
            decision = robot_control_step(&control, &snapshot, now,
                                           ROBOT_DRIVE_ENABLE && !APP_TEST);
        }
        /* Sensor history belongs to control.latched and its recovery dwell.
         * Do not reassert withdrawn sensor flags every stopped cycle. */
        UB permanent = decision.stop_causes & (UB)~ROBOT_SENSOR_FAULTS;
        if (permanent) robot_request_stop(permanent);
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
                decision = (RobotDecision){0, 0, ROBOT_FAULT_STOP, stop};
            } else if (robot_scan_active() || robot_range_blocked()) {
                motor_stop();
                decision = (RobotDecision){0, 0, ROBOT_OBSTACLE_HOLD, 0};
            } else if (!motor_run_for(decision.left_duty, decision.right_duty,
                                      ROBOT_CONTROL_MAX_GAP_MS)) {
                motor_stop();
                robot_request_stop(ROBOT_FAULT_MOTOR);
                decision = (RobotDecision){0, 0, ROBOT_FAULT_STOP, ROBOT_FAULT_MOTOR};
            }
        } else motor_stop();
        commanded_motion = decision.left_duty || decision.right_duty;
        RobotMotor motor = {.timestamp_ms = now,
            .left_duty = decision.left_duty, .right_duty = decision.right_duty,
            .measured_valid = false}; /* Never present PWM as speed/distance. */
        (void)robot_publish_motor(&motor, decision.mode, max_gap, misses);
        robot_wait_period(now, ROBOT_MOTOR_PERIOD_MS, TRUE);
    }
}
