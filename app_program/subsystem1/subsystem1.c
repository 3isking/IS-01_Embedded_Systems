#include "subsystem1.h"
#include "telemetry.h"
#include "telemetry_net.h"
#include "../runtime_stats.h"
#include "../gpio_irq.h"
#include "../robot_state.h"
#include "../robot_config.h"
#include "../subsystem4/terrain_config.h"
#if TERRAIN_SERIAL_DEBUG
#include "../subsystem4/drv_lsm303d.h"
#endif
#if TM_WIFI_CYW43
#include "cyw43_utk.h"
#endif
#if TM_CONSOLE_USB_CDC
IMPORT volatile UW tm_usb_enqueue_max_us, tm_usb_records_dropped, tm_usb_dropped;
IMPORT volatile UW tm_usb_irq_max_us, tm_usb_irq_priority;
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
    tm_printf((UB*)"FIRMWARE: lightweight-telemetry-v5 encoder-bypass-option built %s %s debug=%u sample=%u ms\n",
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
    tm_printf((UB*)"RAMP: firmware imu-only-status-v1; unavailable diagnostics every %u ms\n",
              (UINT)TERRAIN_UNAVAILABLE_REPORT_MS);
#if TERRAIN_SERIAL_DEBUG && TERRAIN_RAW_DEBUG
    tm_printf((UB*)"IMU RAW: calibration BYPASSED; unzeroed/unfiltered values, independent of motor status.\n");
    tm_printf((UB*)"IMU RAW: cdeg=0.01 deg; mg=0.001 g. Send several lines at REST, then front ball on 1 cm ramp (rear wheels on floor).\n");
#elif TERRAIN_SERIAL_DEBUG
    tm_printf((UB*)"IMU: cdeg=0.01 deg; preset_baseline=%u rest=%d cdeg.\n",
              (UINT)TERRAIN_USE_PRESET_BASELINE, (INT)TERRAIN_REST_PITCH_CDEG);
    tm_printf((UB*)"IMU: relative references 10 mm=%u cdeg, %u mm=%u cdeg.\n",
              (UINT)TERRAIN_CALIBRATION_TILT_CDEG, (UINT)TERRAIN_SECOND_HEIGHT_MM,
              (UINT)TERRAIN_SECOND_CALIBRATION_TILT_CDEG);
#endif
    UW last_nav = robot_now_ms() - 1000u, last_timing = robot_now_ms();
    for (;;) {
        telem_net_prepare(); /* bounded 5 Hz preparation, before serial work */
        if (robot_now_ms() - last_timing >= 5000u) {
            last_timing = robot_now_ms();
            tm_printf((UB*)"TIMING us: gap_max line=%u motor=%u imu=%u | work_max line=%u motor=%u imu=%u json=%u publish=%u | late line=%u motor=%u imu=%u\n",
                runtime_line.gap_max_us, runtime_motor.gap_max_us, runtime_terrain.gap_max_us,
                runtime_line.work_max_us, runtime_motor.work_max_us, runtime_terrain.work_max_us,
                runtime_telem.work_max_us, runtime_publish.work_max_us,
                runtime_line.late, runtime_motor.late, runtime_terrain.late);
#if TM_CONSOLE_USB_CDC
            tm_printf((UB*)"OUTPUT: usb_enqueue_max=%u us usb_irq_max=%u us usb_irq_pri=%u gpio_irq_pri=%u dropped=%u records/%u bytes\n",
                tm_usb_enqueue_max_us, tm_usb_irq_max_us, tm_usb_irq_priority,
                app_gpio_irq_priority(), tm_usb_records_dropped, tm_usb_dropped);
#endif
        }
        telem_ramp_drain(); // One concise result per ramp; verbose IMU stays off.
#if ROBOT_BARCODE_DEBUG
        telem_barcode_debug_drain();
#endif
        /* Drain queued results at 100 ms; keep existing NAV output at 1 Hz. */
        if (robot_now_ms() - last_nav < 1000u) {
            tk_dly_tsk(100);
            continue;
        }
        last_nav = robot_now_ms();
        RobotSnapshot s;
        ER er = robot_snapshot(&s);
        if (er == E_OK) {
            UW now = robot_now_ms();
#if TERRAIN_SERIAL_DEBUG && TERRAIN_RAW_DEBUG
            const ImuDiagnostics *imu = &s.terrain.sensor;
            tm_printf((UB*)"IMU BUS: sensor=%s addr=0x%02x SDA=%u SCL=%u error=%s abort=0x%08x attempts=%u\n",
                      lsm303d_kind_name(imu->kind), (UINT)imu->address,
                      (UINT)(imu->pins & 1u), (UINT)((imu->pins >> 1) & 1u),
                      lsm303d_error_name(imu->error), (UINT)imu->abort_source,
                      (UINT)imu->attempts);
            tm_printf((UB*)"IMU PROBE: 1e=%02x/%s 1d=%02x/%s 19=%02x/%s 18=%02x/%s (WHO_AM_I/result)\n",
                      (UINT)imu->probe_id[0], lsm303d_error_name(imu->probe_error[0]),
                      (UINT)imu->probe_id[1], lsm303d_error_name(imu->probe_error[1]),
                      (UINT)imu->probe_id[2], lsm303d_error_name(imu->probe_error[2]),
                      (UINT)imu->probe_id[3], lsm303d_error_name(imu->probe_error[3]));
            if (s.terrain.state == TERRAIN_RAW && s.terrain.raw_valid) {
                tm_printf((UB*)"IMU RAW: pitch_cdeg=%d ax_mg=%d ay_mg=%d az_mg=%d norm_mg=%u faults=%u age=%u ms\n",
                          (INT)s.terrain.raw_pitch_cdeg, (INT)s.terrain.accel_mg[0],
                          (INT)s.terrain.accel_mg[1], (INT)s.terrain.accel_mg[2],
                          (UINT)s.terrain.norm_mg, (UINT)s.terrain.faults,
                          (UINT)(now - s.terrain.timestamp_ms));
            } else {
                tm_printf((UB*)"IMU RAW: NO_DATA faults=%u age=%u ms; see IMU BUS/PROBE above (I2C1 SDA=GP2 SCL=GP3).\n",
                          (UINT)s.terrain.faults, (UINT)(now - s.terrain.timestamp_ms));
            }
#elif TERRAIN_SERIAL_DEBUG
            tm_printf((UB*)"IMU: state=%s tilt_cdeg=%d peak_tilt_cdeg=%u tilt_ok=%u height=%u mm peak=%u mm height_ok=%u faults=%u age=%u ms\n",
                      terrain_state_name(s.terrain.state), (INT)s.terrain.pitch_cdeg,
                      (UINT)s.terrain.peak_tilt_cdeg,
                      (UINT)!!(s.terrain.flags & TERRAIN_TILT_VALID),
                      (UINT)s.terrain.height_mm, (UINT)s.terrain.peak_mm,
                      (UINT)!!(s.terrain.flags & TERRAIN_VALID), (UINT)s.terrain.faults,
                      (UINT)(now - s.terrain.timestamp_ms));
#endif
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
            // tm_printf((UB*)"NAV: drive=%u test=%u encoder_fb=%u mode=%s wait=%s duty=%d/%d stop=%u [motor=%u line=%u range=%u system=%u] faults=%u\n",
            //           (UINT)(ROBOT_DRIVE_ENABLE && !APP_TEST), (UINT)APP_TEST,
            //           (UINT)ROBOT_ENCODER_FEEDBACK_ENABLE, mode, wait,
            //           (INT)s.motor.left_duty, (INT)s.motor.right_duty, (UINT)s.stop_latched,
            //           (UINT)!!(s.stop_latched & ROBOT_FAULT_MOTOR),
            //           (UINT)!!(s.stop_latched & ROBOT_FAULT_LINE),
            //           (UINT)!!(s.stop_latched & ROBOT_FAULT_RANGE),
            //           (UINT)!!(s.stop_latched & ROBOT_FAULT_SYSTEM), (UINT)s.faults);
#if TM_WIFI_CYW43
            T_CYW43_UTK_STATUS w;
            cyw43_utk_get_status(&w);
            uint32_t ip = w.ip_addr;
            // tm_printf((UB*)"NAV: wifi=%s ip=%u.%u.%u.%u mqtt=%s | IR GP26=%u GP27=%u barcode GP28=%u line=%s steer=%d age=%u ms | range=%u cm %s err=%u age=%u ms | motor age=%u ms gap_max=%u ms\n",
            //           w.ready ? wifi_state_str(w.link_status) : "INIT",
            //           (UINT)(ip & 0xffu), (UINT)((ip >> 8) & 0xffu),
            //           (UINT)((ip >> 16) & 0xffu), (UINT)((ip >> 24) & 0xffu),
            //           (s.faults & ROBOT_FAULT_NETWORK) ? "WAIT" : "OK",
            //           (UINT)s.line.raw[0], (UINT)s.line.raw[1], (UINT)s.line.raw[2],
            //           line, (INT)s.line.error, (UINT)(now - s.line.timestamp_ms),
            //           (UINT)s.range.distance_cm, range, (UINT)s.range.error,
            //           (UINT)(now - s.range.timestamp_ms), (UINT)(now - s.motor.timestamp_ms),
            //           (UINT)s.motor_gap_max_ms);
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
        tk_dly_tsk(100);
    }
}

EXPORT ER subsystem1_init(void) { return telemetry_init(); }
EXPORT ER subsystem1_start(void)
{
    ID tid = app_start_task(nav_status_task, 24, TP_PRC1, "nav_status");
    return tid < E_OK ? tid : E_OK;
}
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
