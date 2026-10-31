/* Telemetry (Buddy 1): outbound status/events only. Runs no navigation logic. */
#include "telemetry.h"
#include "telemetry_net.h"
#include "../robot_state.h"
#include "../robot_config.h"

#define TELEM_EVT_SLOTS 32u

typedef struct {
    UW time_ms;
    UB src, evt;
    H value;
} T_TELEM_EVT;

LOCAL ID mbf_telem, mbf_barcode_debug;
LOCAL volatile UW barcode_debug_dropped;
LOCAL volatile UW dropped, sequence;

EXPORT ER telemetry_init(void)
{
    T_CMBF cmbf = {0};
    cmbf.mbfatr = TA_TFIFO;
    cmbf.bufsz = TELEM_EVT_SLOTS * (sizeof(T_TELEM_EVT) + 4u);
    cmbf.maxmsz = sizeof(T_TELEM_EVT);
    mbf_telem = tk_cre_mbf(&cmbf);
    if (mbf_telem < E_OK) return mbf_telem;
    cmbf.maxmsz = sizeof(BarcodeDebug);
    cmbf.bufsz = 32u * (sizeof(BarcodeDebug) + 4u);
    mbf_barcode_debug = tk_cre_mbf(&cmbf);
    return mbf_barcode_debug < E_OK ? mbf_barcode_debug : E_OK;
}

EXPORT void telem_barcode_debug(const BarcodeDebug *record)
{
    if (mbf_barcode_debug <= 0 ||
        tk_snd_mbf(mbf_barcode_debug, record, sizeof(*record), TMO_POL) != E_OK)
        barcode_debug_dropped++;
}

EXPORT void telem_barcode_debug_drain(void)
{
    BarcodeDebug e;
    static UW reported_drops;
    /* Bound console work; drop debug records rather than block acquisition. */
    for (unsigned n = 0; n < 8 && mbf_barcode_debug > 0; ++n) {
        if (tk_rcv_mbf(mbf_barcode_debug, &e, TMO_POL) != (INT)sizeof(e)) break;
        if (e.kind == BARCODE_DEBUG_STATUS) {
            tm_printf((UB*)"BC: t=%u ms GP28 raw=%u min/max=%u/%u level=%d/1000 %s adc=%s decode=%s edges=%u samples=%u adc_err=%u gap_max=%u us\n",
                      (UINT)(e.time_us / 1000u), (UINT)e.raw, (UINT)e.min_raw,
                      (UINT)e.max_raw, (INT)e.level, e.black_now ? "BLACK" : "WHITE",
                      e.adc_ok ? "OK" : "FAIL", e.enabled ? "ON" : "OFF",
                      (UINT)e.edges, (UINT)e.samples, (UINT)e.adc_errors, (UINT)e.max_gap_us);
            tm_printf((UB*)"BC: cal white=%u black=%u switch_black~%d switch_white~%d levels=%u/%u active=%u runs=%u/9 chars=%u narrow=%u us bias=%d us\n",
                      (UINT)e.white, (UINT)e.black,
                      (INT)e.white + ((INT)e.black - e.white) * ROBOT_BARCODE_BLACK_LEVEL / 1000,
                      (INT)e.white + ((INT)e.black - e.white) * ROBOT_BARCODE_WHITE_LEVEL / 1000,
                      (UINT)ROBOT_BARCODE_BLACK_LEVEL, (UINT)ROBOT_BARCODE_WHITE_LEVEL,
                      (UINT)e.active, (UINT)e.count, (UINT)e.length, (UINT)e.narrow_us,
                      (INT)e.bias_us);
        } else if (e.kind == BARCODE_DEBUG_EDGE) {
            int64_t adjusted = code39_adjust_width(e.width_us, !e.black_now, e.bias_us);
            char classification = adjusted > 0 && adjusted <= UINT32_MAX
                ? code39_width_class((uint32_t)adjusted, e.narrow_us) : '?';
            const char *width = classification == 'S' ? "SHORT" :
                                classification == 'L' ? "LONG" :
                                classification == '!' ? "TOO_FAST" : "UNKNOWN";
            tm_printf((UB*)"BC: t=%u ms %s->%s raw=%u level=%d ended_%s=%u us %s narrow=%u us bias=%d us\n",
                      (UINT)(e.time_us / 1000u), e.black_now ? "WHITE" : "BLACK",
                      e.black_now ? "BLACK" : "WHITE", (UINT)e.raw, (INT)e.level,
                      e.black_now ? "space" : "bar", (UINT)e.width_us, width,
                      (UINT)e.narrow_us, (INT)e.bias_us);
        } else {
            tm_printf((UB*)"BC: t=%u ms %s char=%c active=%u runs=%u/9 chars=%u narrow=%u us bias=%d us text=[%s]\n",
                      (UINT)(e.time_us / 1000u), code39_event_name((Code39Event)e.event),
                      e.character ? e.character : '?', (UINT)e.active, (UINT)e.count,
                      (UINT)e.length, (UINT)e.narrow_us, (INT)e.bias_us, e.text);
            if (e.event == CODE39_COMPLETE)
                tm_printf((UB*)"BARCODE: Code39 %s\n", e.text);
        }
    }
    UW drops = barcode_debug_dropped;
    if (drops != reported_drops) {
        tm_printf((UB*)"BC: debug records dropped=%u (rate limited)\n", (UINT)drops);
        reported_drops = drops;
    }
}

EXPORT void telem_log(UB src, UB evt, H value)
{
    T_TELEM_EVT e = {robot_now_ms(), src, evt, value};
    if (mbf_telem <= 0 || tk_snd_mbf(mbf_telem, &e, sizeof(e), TMO_POL) != E_OK)
        dropped++;
}

EXPORT void telem_net_connected(int connected)
{
    robot_network_status(connected ? TRUE : FALSE);
}

EXPORT int telem_net_status_json(char *buf, int max)
{
    RobotSnapshot s;
    if (max < TELEM_JSON_MAX || robot_snapshot(&s) != E_OK) return 0;
    UW now = robot_now_ms();
    /* Integers only (tm_sprintf lacks %f). Pitch is centidegrees. Measured
     * distance/speed are explicitly invalid until encoders are calibrated. */
    return tm_sprintf((UB*)buf, (const UB*)
        "{\"seq\":%u,\"t\":%u,\"mode\":%u,\"fault\":%u,\"stop\":%u,"
        "\"line\":{\"st\":%u,\"err\":%d,\"age\":%u},"
        "\"range\":{\"cm\":%u,\"st\":%u,\"age\":%u},"
        "\"duty\":[%d,%d],\"odo\":{\"valid\":%u,\"mm\":%d,\"mm_s\":%d},"
        "\"hump\":{\"st\":%u,\"flags\":%u,\"pitch\":%d,\"h\":%u,\"peak\":%u,\"max\":%u},"
        "\"ctl\":{\"gap_max\":%u,\"miss\":%u},\"drop\":%u}",
        (UINT)sequence++, (UINT)now, (UINT)s.mode, (UINT)s.faults, (UINT)s.stop_latched,
        (UINT)s.line.state, (INT)s.line.error, (UINT)(now - s.line.timestamp_ms),
        (UINT)s.range.distance_cm, (UINT)s.range.state, (UINT)(now - s.range.timestamp_ms),
        (INT)s.motor.left_duty, (INT)s.motor.right_duty, (UINT)s.motor.measured_valid,
        (INT)s.motor.distance_mm, (INT)s.motor.speed_mm_s,
        (UINT)s.terrain.state, (UINT)s.terrain.flags, (INT)s.terrain.pitch_cdeg,
        (UINT)s.terrain.height_mm, (UINT)s.terrain.peak_mm, (UINT)s.terrain.max_peak_mm,
        (UINT)s.motor_gap_max_ms, (UINT)s.motor_missed_deadlines, (UINT)dropped);
}

LOCAL const char *const src_name[] = {"?", "motor", "ultra", "line", "barcode", "imu", "nav"};
LOCAL const char *const evt_name[] = {"?", "obstacle", "clear", "stall", "barcode", "state", "hump"};
#define NAME(table, i) (((UINT)(i) < sizeof(table) / sizeof((table)[0])) ? (table)[(i)] : "?")

EXPORT int telem_net_event_json(char *buf, int max)
{
    T_TELEM_EVT e;
    if (max < TELEM_JSON_MAX || mbf_telem <= 0 ||
        tk_rcv_mbf(mbf_telem, &e, TMO_POL) != (INT)sizeof(e)) return 0;
    return tm_sprintf((UB*)buf,
        (const UB*)"{\"t\":%u,\"src\":\"%s\",\"evt\":\"%s\",\"v\":%d}",
        (UINT)e.time_ms, NAME(src_name, e.src), NAME(evt_name, e.evt), (INT)e.value);
}
