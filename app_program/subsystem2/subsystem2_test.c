#include "subsystem2.h"
#include "../robot_state.h"
#include "../test_report.h"

#if APP_TEST
EXPORT void subsystem2_test(void)
{
    RobotSnapshot snapshot;
    TEST_INIT();
    /* Never call motor_stop() here: from a non-owner it is a stop request. */
    TEST_CHECK("S2-M01", !motor_forward(10.0f),
               "non-owner task cannot command movement");
    motor_feedback_t feedback = motor_get_feedback();
    TEST_CHECK("S2-M02", feedback.commanded_left_duty_percent == 0.0f &&
               feedback.commanded_right_duty_percent == 0.0f &&
               !feedback.measured_motion_available,
               "motor outputs remain zero; no measured motion claimed");
    tk_dly_tsk(50);
    TEST_CHECK("S2-M03", robot_snapshot(&snapshot) == E_OK &&
               robot_now_ms() - snapshot.motor.timestamp_ms <= 50 &&
               snapshot.mode != ROBOT_FOLLOWING,
               "motor control loop is running with drive inhibited");
    TEST_SUMMARY("subsystem2");
}
#endif
