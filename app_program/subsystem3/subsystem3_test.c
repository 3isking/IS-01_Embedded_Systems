#include "subsystem3.h"
#include "../robot_state.h"
#include "../robot_config.h"
#include "../test_report.h"

#if APP_TEST
EXPORT void subsystem3_test(void)
{
    RobotSnapshot snapshot;
    UW start = robot_now_ms();
    TEST_INIT();
    /* Calibration waits for two GP20 button presses (WHITE, then BLACK).
     * Allow the operator up to 60 s to complete both. */
    while (robot_now_ms() - start < 60000) {
        if (robot_snapshot(&snapshot) == E_OK &&
            snapshot.line.state != ROBOT_LINE_INIT) break;
        tk_dly_tsk(100);
    }
    TEST_CHECK("S3-L01", robot_snapshot(&snapshot) == E_OK &&
               snapshot.line.state != ROBOT_LINE_INIT &&
               robot_now_ms() - snapshot.line.timestamp_ms <= ROBOT_LINE_MAX_AGE_MS,
               "line task publishes fresh classified samples");
    TEST_CHECK("S3-L02", snapshot.line.state != ROBOT_LINE_FAULT,
               "three-channel IR calibration has usable contrast");
    TEST_SUMMARY("subsystem3");
}
#endif
