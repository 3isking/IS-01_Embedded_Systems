#include "subsystem1.h"
#include "telemetry.h"
#include "../robot_state.h"
#include "../robot_config.h"

/* Low-priority, compact diagnostics. Full sensor detail stays in MQTT status.
 * Poll once a second; print on mode/fault changes or a five-second heartbeat. */
static void nav_status_task(INT stacd, void *exinf)
{
    (void)stacd; (void)exinf;
    static const char *const modes[] = {
        "INIT", "DISARMED", "FOLLOW", "LINE_WAIT", "OBSTACLE", "FAULT"
    };
    bool printed = false;
    UW last_print = 0;
    UB last_mode = 0, last_faults = 0, last_stop = 0;
    ER last_error = E_OK;
#if !ROBOT_ULTRASONIC_STOP_ENABLE
    tm_printf((UB*)"WARNING: ultrasonic stopping DISABLED; no obstacle protection\n");
#endif
    for (;;) {
#if ROBOT_BARCODE_DEBUG
        telem_barcode_debug_drain();
#endif
        RobotSnapshot s;
        UW now = robot_now_ms();
        ER er = robot_snapshot(&s);
        if (er == E_OK) {
            if (!printed || last_error != E_OK || s.mode != last_mode ||
                s.faults != last_faults || s.stop_latched != last_stop ||
                now - last_print >= 5000u) {
                const char *mode = s.mode < sizeof(modes)/sizeof(modes[0]) ? modes[s.mode] : "?";
                tm_printf((UB*)"NAV: %s duty=%d/%d fault=%u stop=%u\n",
                          mode, (INT)s.motor.left_duty, (INT)s.motor.right_duty,
                          (UINT)s.faults, (UINT)s.stop_latched);
#if ROBOT_BARCODE_DEBUG
                tm_printf((UB*)"BC: GP28 raw=%u\n", (UINT)s.line.raw[2]);
#endif
                printed = true;
                last_print = now;
                last_mode = s.mode;
                last_faults = s.faults;
                last_stop = s.stop_latched;
            }
        } else if (er != last_error || now - last_print >= 5000u) {
            tm_printf((UB*)"NAV: snapshot error %d\n", (INT)er);
            last_print = now;
        }
        last_error = er;
        tk_dly_tsk(1000);
    }
}

EXPORT ER subsystem1_init(void) { return telemetry_init(); }
EXPORT ER subsystem1_start(void)
{
    ID tid = app_start_task(nav_status_task, 24, TP_PRC1, "nav_status");
    return tid < E_OK ? tid : E_OK;
}
