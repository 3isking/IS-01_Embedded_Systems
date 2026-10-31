#include "subsystem1.h"
#include "telemetry.h"
#include "../robot_state.h"
#include "../robot_config.h"
#if TM_WIFI_CYW43
#include "cyw43_utk.h"
#endif

#if TM_WIFI_CYW43
static const char *wifi_state_str(int32_t link)
{
    switch (link) {
    case 0:  return "DOWN";
    case 1:  return "JOINING";
    case 2:  return "NOIP";
    case 3:  return "UP";
    case -1: return "FAIL";
    case -2: return "NONET";
    case -3: return "BADAUTH";
    default: return "?";
    }
}
#endif

/* Debug output belongs in a low-priority task, never the motor control loop.
 * robot_snapshot releases its mutex before we format or print anything. */
static void nav_status_task(INT stacd, void *exinf)
{
    (void)stacd; (void)exinf;
    static const char *const modes[] = {
        "INITIALISING", "DISARMED", "FOLLOWING", "LINE_WAIT", "OBSTACLE_HOLD", "FAULT_STOP"
    };
    static const char *const lines[] = {"INIT", "FOUND", "LOST", "BOTH_BLACK", "FAULT"};
    static const char *const ranges[] = {"INIT", "CLEAR", "BLOCKED", "FAULT"};
    tm_printf((UB*)"FIRMWARE: ROOT barcode-debug-v6 sensitive-scan built %s %s debug=%u sample=%u ms\n",
              __DATE__, __TIME__, (UINT)ROBOT_BARCODE_DEBUG, (UINT)ROBOT_LINE_PERIOD_MS);
    tm_printf((UB*)"DRIVE: slow profile cruise=%u steer_trim=%u sharp=%u boost=%u (PWM percent)\n",
              (UINT)ROBOT_BASE_DUTY, (UINT)ROBOT_STEER_DUTY,
              (UINT)ROBOT_SHARP_OUTER_DUTY, (UINT)ROBOT_SHARP_BOOST_MAX);
    UW tick = in_w(RP2040_WATCHDOG_TICK_REG);
    tm_printf((UB*)"TIMER: tick_cycles=%u expected=%u running=%u (1 us/tick)\n",
              (UINT)(tick & RP2040_WATCHDOG_TICK_CYCLES), (UINT)XOSC_MHz,
              (UINT)!!(tick & RP2040_WATCHDOG_TICK_RUNNING));
#if !ROBOT_ULTRASONIC_STOP_ENABLE
    tm_printf((UB*)"WARNING: ultrasonic stopping DISABLED for testing; no obstacle protection\n");
#endif
    UW last_nav = robot_now_ms() - 1000u;
    for (;;) {
#if ROBOT_BARCODE_DEBUG
        telem_barcode_debug_drain();
#endif
        /* Drain barcode records at 100 ms; keep existing NAV output at 1 Hz. */
        if (robot_now_ms() - last_nav < 1000u) {
            tk_dly_tsk(100);
            continue;
        }
        last_nav = robot_now_ms();
        RobotSnapshot s;
        ER er = robot_snapshot(&s);
        if (er == E_OK) {
            UW now = robot_now_ms();
            const char *mode = s.mode < sizeof(modes) / sizeof(modes[0]) ? modes[s.mode] : "?";
            const char *line = s.line.state < sizeof(lines) / sizeof(lines[0]) ? lines[s.line.state] : "?";
            const char *range = s.range.state < sizeof(ranges) / sizeof(ranges[0]) ? ranges[s.range.state] : "?";
            const char *wait = "NONE";
            if (s.mode == ROBOT_FAULT_STOP)
                wait = (s.stop_latched & (UB)~ROBOT_SENSOR_FAULTS) ?
                       "RESET_REQUIRED" : "SENSOR_RECOVERY";
            if (s.mode == ROBOT_INITIALISING) {
                if (s.line.state == ROBOT_LINE_INIT) wait = "CAL_IR";
                else if (s.line.state == ROBOT_LINE_AMBIGUOUS) wait = "BOTH_BLACK(air/black)";
                else if (s.line.state != ROBOT_LINE_FOUND ||
                         now - s.line.timestamp_ms > ROBOT_LINE_MAX_AGE_MS) wait = "IR_NOT_READY";
                else if (ROBOT_ULTRASONIC_STOP_ENABLE &&
                         s.range.state == ROBOT_RANGE_INIT) wait = "US_INIT";
                else if (ROBOT_ULTRASONIC_STOP_ENABLE &&
                         s.range.state == ROBOT_RANGE_BLOCKED) wait = "US_BLOCKED";
                else if (ROBOT_ULTRASONIC_STOP_ENABLE &&
                         (s.range.state != ROBOT_RANGE_CLEAR || s.range.error ||
                          !s.range.distance_cm ||
                          now - s.range.timestamp_ms > ROBOT_RANGE_MAX_AGE_MS)) wait = "US_NOT_READY";
                else wait = "DWELL";
            }
            tm_printf((UB*)"NAV: drive=%u test=%u mode=%s wait=%s duty=%d/%d stop=%u [motor=%u line=%u range=%u system=%u] faults=%u\n",
                      (UINT)(ROBOT_DRIVE_ENABLE && !APP_TEST), (UINT)APP_TEST, mode, wait,
                      (INT)s.motor.left_duty, (INT)s.motor.right_duty, (UINT)s.stop_latched,
                      (UINT)!!(s.stop_latched & ROBOT_FAULT_MOTOR),
                      (UINT)!!(s.stop_latched & ROBOT_FAULT_LINE),
                      (UINT)!!(s.stop_latched & ROBOT_FAULT_RANGE),
                      (UINT)!!(s.stop_latched & ROBOT_FAULT_SYSTEM), (UINT)s.faults);
#if TM_WIFI_CYW43
            T_CYW43_UTK_STATUS w;
            cyw43_utk_get_status(&w);
            uint32_t ip = w.ip_addr;
            tm_printf((UB*)"NAV: wifi=%s ip=%u.%u.%u.%u mqtt=%s | IR GP26=%u GP27=%u barcode GP28=%u line=%s steer=%d age=%u ms | range=%u cm %s err=%u age=%u ms | motor age=%u ms gap_max=%u ms\n",
                      w.ready ? wifi_state_str(w.link_status) : "INIT",
                      (UINT)(ip & 0xffu), (UINT)((ip >> 8) & 0xffu),
                      (UINT)((ip >> 16) & 0xffu), (UINT)((ip >> 24) & 0xffu),
                      (s.faults & ROBOT_FAULT_NETWORK) ? "WAIT" : "OK",
                      (UINT)s.line.raw[0], (UINT)s.line.raw[1], (UINT)s.line.raw[2],
                      line, (INT)s.line.error, (UINT)(now - s.line.timestamp_ms),
                      (UINT)s.range.distance_cm, range, (UINT)s.range.error,
                      (UINT)(now - s.range.timestamp_ms), (UINT)(now - s.motor.timestamp_ms),
                      (UINT)s.motor_gap_max_ms);
#else
            tm_printf((UB*)"NAV: IR GP26=%u GP27=%u barcode GP28=%u line=%s steer=%d age=%u ms | range=%u cm %s err=%u age=%u ms | motor age=%u ms gap_max=%u ms\n",
                      (UINT)s.line.raw[0], (UINT)s.line.raw[1], (UINT)s.line.raw[2],
                      line, (INT)s.line.error, (UINT)(now - s.line.timestamp_ms),
                      (UINT)s.range.distance_cm, range, (UINT)s.range.error,
                      (UINT)(now - s.range.timestamp_ms), (UINT)(now - s.motor.timestamp_ms),
                      (UINT)s.motor_gap_max_ms);
#endif
        } else {
            tm_printf((UB*)"NAV: snapshot unavailable (%d); retrying next second\n", (INT)er);
        }
#if ROBOT_BARCODE_DEBUG
        tk_dly_tsk(100);
#else
        tk_dly_tsk(1000);
#endif
    }
}

EXPORT ER subsystem1_init(void) { return telemetry_init(); }
EXPORT ER subsystem1_start(void)
{
    ID tid = app_start_task(nav_status_task, 24, TP_PRC1, "nav_status");
    return tid < E_OK ? tid : E_OK;
}
