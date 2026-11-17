/* Telemetry (Buddy 1): outbound status/events only. Runs no navigation logic. */
#include "telemetry.h"
#include "telemetry_net.h"
#include "../robot_state.h"
#include "../robot_config.h"
#include "../runtime_stats.h"
#include "../subsystem4/drv_lsm303d.h"
#include "../subsystem4/terrain_config.h"
#include "telemetry_log_buffer.h"
#include "serial_log_filter.h"

/* Called only for physical serial output, after the MQTT log tap. */
EXPORT int telem_serial_allowed(const unsigned char *buf, int size)
{
#if ROBOT_MOVEMENT_SERIAL_ONLY
    return movement_serial_log_allowed(buf, size);
#else
    (void)buf; (void)size;
    return 1;
#endif
}
#if TK_SUPPORT_SMP
#include <tk/smp.h>
#endif

/* Static storage captures boot output too. Never call tm_printf here: this
 * is called by the console itself, potentially with interrupts disabled. */
LOCAL TelemLogBuffer serial_log;
EXPORT volatile UW telem_serial_lock_drops;
#if TK_SUPPORT_SMP
LOCAL T_SPLOCK serial_log_lock;
#endif

LOCAL int serial_lock(UINT *state)
{
#if TK_SUPPORT_SMP
    return ISpinTryLock(&serial_log_lock, state) == E_OK;
#else
    DI(*state);
    return 1;
#endif
}

LOCAL void serial_unlock(UINT state)
{
#if TK_SUPPORT_SMP
    (void)ISpinUnlock(&serial_log_lock, state);
#else
    EI(state);
#endif
}

EXPORT void telem_console_write(const unsigned char *buf, int size)
{
    UINT state;
    if (size <= 0) return;
    if (!serial_lock(&state)) {
#if TK_SUPPORT_SMP
        (void)atomic_inc((UW *)&telem_serial_lock_drops);
#else
        ++telem_serial_lock_drops;
#endif
        return;
    }
    telem_log_buffer_put(&serial_log, (const char *)buf, (unsigned)size);
    serial_unlock(state);
}

EXPORT int telem_net_log_peek(char *buf, int max)
{
    UINT state;
    if (max <= 0 || !serial_lock(&state)) return 0;
    unsigned n = telem_log_buffer_peek(&serial_log, buf, (unsigned)max);
    serial_unlock(state);
    return (int)n;
}

EXPORT int telem_net_log_consume(int size)
{
    UINT state;
    if (size <= 0 || !serial_lock(&state)) return 0;
    telem_log_buffer_consume(&serial_log, (unsigned)size);
    serial_unlock(state);
    return 1;
}

#define TELEM_EVT_SLOTS 32u

typedef struct {
    UW time_ms;
    UB src, evt;
    H value;
} T_TELEM_EVT;

enum { RAMP_COMPLETE, RAMP_FAULT, RAMP_RECOVERED, RAMP_UNAVAILABLE };
typedef struct {
    UH norm_mg, gap_ms, recovery_ms;
    H raw_pitch_cdeg, baseline_cdeg;
    UB kind, peak_mm, faults, i2c_error, estimated, state, raw_valid;
} T_RAMP_REPORT;

LOCAL ID mbf_telem, mbf_barcode, mbf_barcode_debug, mbf_ramp;
LOCAL ID mbf_status_packet, mbf_event_packet;
LOCAL volatile int network_connected;
/* Network owner writes; status task only reads. */
LOCAL volatile UW publish_errors;
LOCAL volatile UW barcode_debug_dropped, ramp_reports_dropped;
LOCAL volatile UW dropped, sequence;

static void drop_event(void)
{
#if TK_SUPPORT_SMP
    atomic_inc((UW *)&dropped); /* only the rare overflow path */
#else
    ++dropped;
#endif
}

EXPORT ER telemetry_init(void)
{
    T_CMBF cmbf = {0};
    cmbf.mbfatr = TA_TFIFO;
    cmbf.bufsz = TELEM_EVT_SLOTS * (sizeof(T_TELEM_EVT) + 4u);
    cmbf.maxmsz = sizeof(T_TELEM_EVT);
    mbf_telem = tk_cre_mbf(&cmbf);
    if (mbf_telem < E_OK) return mbf_telem;
    cmbf.bufsz = 4u * (((CODE39_MAX_TEXT + 1u + 3u) / 4u) * 4u + 4u);
    cmbf.maxmsz = CODE39_MAX_TEXT + 1u;
    mbf_barcode = tk_cre_mbf(&cmbf);
    if (mbf_barcode < E_OK) return mbf_barcode;
    cmbf.maxmsz = sizeof(BarcodeDebug);
    cmbf.bufsz = 32u * ((sizeof(BarcodeDebug) + 3u) / 4u * 4u + 4u);
    mbf_barcode_debug = tk_cre_mbf(&cmbf);
    if (mbf_barcode_debug < E_OK) return mbf_barcode_debug;
    cmbf.maxmsz = sizeof(T_RAMP_REPORT);
    cmbf.bufsz = 8u * ((sizeof(T_RAMP_REPORT) + 3u) / 4u * 4u + 4u);
    mbf_ramp = tk_cre_mbf(&cmbf);
    if (mbf_ramp < E_OK) return mbf_ramp;
    cmbf.maxmsz = TELEM_JSON_MAX;
    cmbf.bufsz = TELEM_JSON_MAX + 4u;
    mbf_status_packet = tk_cre_mbf(&cmbf);
    if (mbf_status_packet < E_OK) return mbf_status_packet;
    cmbf.maxmsz = TELEM_EVENT_JSON_MAX;
    cmbf.bufsz = 8u * (TELEM_EVENT_JSON_MAX + 4u);
    mbf_event_packet = tk_cre_mbf(&cmbf);
    return mbf_event_packet < E_OK ? mbf_event_packet : E_OK;
}

static void ramp_report(const T_RAMP_REPORT *report)
{
    if (mbf_ramp <= 0 || tk_snd_mbf(mbf_ramp, report, sizeof(*report), TMO_POL) != E_OK)
        ramp_reports_dropped++;
}

EXPORT void telem_ramp_complete(UB peak_mm, UB estimated)
{
    T_RAMP_REPORT r = {.kind = RAMP_COMPLETE, .peak_mm = peak_mm, .estimated = estimated};
    ramp_report(&r);
}

EXPORT void telem_ramp_fault(UB faults, UH norm_mg, UH gap_ms, UB i2c_error)
{
    T_RAMP_REPORT r = {.kind = RAMP_FAULT, .faults = faults, .norm_mg = norm_mg,
                      .gap_ms = gap_ms, .i2c_error = i2c_error};
    ramp_report(&r);
}

EXPORT void telem_ramp_recovered(void)
{
    T_RAMP_REPORT r = {.kind = RAMP_RECOVERED};
    ramp_report(&r);
}

EXPORT void telem_ramp_unavailable(UB state, UB faults, H pitch_cdeg, H baseline_cdeg,
                                  UH norm_mg, UH recovery_ms, UB raw_valid, UB i2c_error)
{
    T_RAMP_REPORT r = {.kind = RAMP_UNAVAILABLE, .state = state, .faults = faults,
        .raw_pitch_cdeg = pitch_cdeg, .baseline_cdeg = baseline_cdeg,
        .norm_mg = norm_mg, .recovery_ms = recovery_ms,
        .raw_valid = raw_valid, .i2c_error = i2c_error};
    ramp_report(&r);
}

EXPORT void telem_ramp_drain(void)
{
    T_RAMP_REPORT r;
    static UW reported_drops;
    for (unsigned n = 0; n < 4 && mbf_ramp > 0; ++n) {
        if (tk_rcv_mbf(mbf_ramp, &r, TMO_POL) != (INT)sizeof(r)) break;
        if (r.kind == RAMP_COMPLETE) {
            UINT peak = r.peak_mm;
            tm_printf((UB*)"RAMP: detected; max height=%u mm (%u.%u cm)%s\n",
                      peak, peak / 10u, peak % 10u,
                      r.estimated ? " [estimate: motion samples skipped]" : "");
        } else if (r.kind == RAMP_FAULT) {
            const char *reason = r.faults & TERRAIN_SENSOR_FAULT ? "sensor/I2C read" :
                r.faults & TERRAIN_TIMING_FAULT ? "stale/late sample" :
                r.faults & TERRAIN_MOTION_FAULT ? "sustained acceleration" :
                r.faults & TERRAIN_RANGE_FAULT ? "height range" : "other";
            tm_printf((UB*)"RAMP: measurement invalid (%s, faults=%u norm=%u mg gap=%u ms I2C=%s); partial ramp discarded\n",
                      reason, (UINT)r.faults, (UINT)r.norm_mg, (UINT)r.gap_ms,
                      lsm303d_error_name(r.i2c_error));
        } else if (r.kind == RAMP_RECOVERED) {
            tm_printf((UB*)"RAMP: IMU recovered at level; ready for next ramp\n");
        } else {
            tm_printf((UB*)"RAMP: unavailable state=%s faults=%u raw=%s pitch=%d cdeg rest=%d+/- %u norm=%u mg recovery=%u/1000 ms I2C=%s\n",
                      terrain_state_name(r.state), (UINT)r.faults,
                      r.raw_valid ? "FRESH" : "NO_DATA", (INT)r.raw_pitch_cdeg,
                      (INT)r.baseline_cdeg, (UINT)(TERRAIN_EXIT_DEG * 100 + 0.5f),
                      (UINT)r.norm_mg, (UINT)r.recovery_ms, lsm303d_error_name(r.i2c_error));
        }
    }
    UW drops = ramp_reports_dropped;
    if (drops != reported_drops) {
        tm_printf((UB*)"RAMP: result reports dropped=%u (serial queue full/unavailable)\n", (UINT)drops);
        reported_drops = drops;
    }
}

EXPORT void telem_barcode_debug(const BarcodeDebug *record)
{
    if (mbf_barcode_debug <= 0 ||
        tk_snd_mbf(mbf_barcode_debug, record, sizeof(*record), TMO_POL) != E_OK)
        barcode_debug_dropped++;
}

EXPORT void telem_barcode(const char *text)
{
    unsigned len = 0;
    while (len < CODE39_MAX_TEXT && text[len]) ++len;
    if (len && (mbf_barcode <= 0 ||
        tk_snd_mbf(mbf_barcode, text, (INT)len, TMO_POL) != E_OK))
        drop_event();
}

EXPORT int telem_net_barcode(char *buf, int max)
{
    if (mbf_barcode <= 0 || max < CODE39_MAX_TEXT + 1) return 0;
    int len = tk_rcv_mbf(mbf_barcode, buf, TMO_POL);
    if (len <= 0) return 0;
    buf[len] = 0;
    return len;
}

EXPORT void telem_barcode_debug_drain(void)
{
    BarcodeDebug e;
    static UW reported_drops;
    /* Bound console work; drop debug records rather than block acquisition. */
    for (unsigned n = 0; n < 8 && mbf_barcode_debug > 0; ++n) {
        if (tk_rcv_mbf(mbf_barcode_debug, &e, TMO_POL) != (INT)sizeof(e)) break;
        if (e.kind == BARCODE_DEBUG_STATUS) {
            // tm_printf((UB*)"BC: t=%u ms GP28 raw=%u min/max=%u/%u level=%d/1000 %s adc=%s decode=%s edges=%u samples=%u adc_err=%u gap_max=%u us\n",
            //           (UINT)(e.time_us / 1000u), (UINT)e.raw, (UINT)e.min_raw,
            //           (UINT)e.max_raw, (INT)e.level, e.black_now ? "BLACK" : "WHITE",
            //           e.adc_ok ? "OK" : "FAIL", e.enabled ? "ON" : "OFF",
            //           (UINT)e.edges, (UINT)e.samples, (UINT)e.adc_errors, (UINT)e.max_gap_us);
            // tm_printf((UB*)"BC: cal white=%u black=%u switch_black~%d switch_white~%d levels=%u/%u active=%u runs=%u/9 chars=%u narrow=%u us bias=%d us\n",
            //           (UINT)e.white, (UINT)e.black,
            //           (INT)e.white + ((INT)e.black - e.white) * ROBOT_BARCODE_BLACK_LEVEL / 1000,
            //           (INT)e.white + ((INT)e.black - e.white) * ROBOT_BARCODE_WHITE_LEVEL / 1000,
            //           (UINT)ROBOT_BARCODE_BLACK_LEVEL, (UINT)ROBOT_BARCODE_WHITE_LEVEL,
            //           (UINT)e.active, (UINT)e.count, (UINT)e.length, (UINT)e.narrow_us,
            //           (INT)e.bias_us);
        } else if (e.kind == BARCODE_DEBUG_EDGE) {
            int64_t adjusted = code39_adjust_width(e.width_us, !e.black_now, e.bias_us);
            char classification = adjusted > 0 && adjusted <= UINT32_MAX
                ? code39_width_class((uint32_t)adjusted, e.narrow_us) : '?';
            const char *width = classification == 'S' ? "SHORT" :
                                classification == 'L' ? "LONG" :
                                classification == '!' ? "TOO_FAST" : "UNKNOWN";
            tm_printf((UB*)"BC: t=%u ms %s->%s raw=%u level=%d ended_%s=%u us %s narrow=%u wide=%u bias=%d us\n",
                      (UINT)(e.time_us / 1000u), e.black_now ? "WHITE" : "BLACK",
                      e.black_now ? "BLACK" : "WHITE", (UINT)e.raw, (INT)e.level,
                      e.black_now ? "space" : "bar", (UINT)e.width_us, width,
                      (UINT)e.narrow_us, (UINT)e.wide_us, (INT)e.bias_us);
        } else {
            // tm_printf((UB*)"BC: t=%u ms %s char=%c active=%u runs=%u/9 chars=%u narrow=%u us bias=%d us text=[%s]\n",
            //           (UINT)(e.time_us / 1000u), code39_event_name((Code39Event)e.event),
            //           e.character ? e.character : '?', (UINT)e.active, (UINT)e.count,
            //           (UINT)e.length, (UINT)e.narrow_us, (INT)e.bias_us, e.text);
            /* Completed text is independently queued as a priority result;
             * debug queue overflow must not lose or duplicate that report. */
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
        drop_event();
}

EXPORT void telem_net_connected(int connected)
{
    connected = connected != 0;
    network_connected = connected; /* single network owner; scalar hand-over */
}

static int prepare_status_json(char *buf, int max)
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
        "\"ctl\":{\"gap_max\":%u,\"miss\":%u,\"encoder_fb\":%u},\"drop\":%u}",
        (UINT)sequence++, (UINT)now, (UINT)s.mode, (UINT)s.faults, (UINT)s.stop_latched,
        (UINT)s.line.state, (INT)s.line.error, (UINT)(now - s.line.timestamp_ms),
        (UINT)s.range.distance_cm, (UINT)s.range.state, (UINT)(now - s.range.timestamp_ms),
        (INT)s.motor.left_duty, (INT)s.motor.right_duty, (UINT)s.motor.measured_valid,
        (INT)s.motor.distance_mm, (INT)s.motor.speed_mm_s,
        (UINT)s.terrain.state, (UINT)s.terrain.flags, (INT)s.terrain.pitch_cdeg,
        (UINT)s.terrain.height_mm, (UINT)s.terrain.peak_mm, (UINT)s.terrain.max_peak_mm,
        (UINT)s.motor_gap_max_ms, (UINT)s.motor_missed_deadlines,
        (UINT)ROBOT_ENCODER_FEEDBACK_ENABLE, (UINT)(dropped + publish_errors));
}

LOCAL const char *const src_name[] = {"?", "motor", "ultra", "line", "barcode", "imu", "nav"};
LOCAL const char *const evt_name[] = {"?", "obstacle", "clear", "stall", "barcode", "state", "hump",
                                          "side", "why"};
#define NAME(table, i) (((UINT)(i) < sizeof(table) / sizeof((table)[0])) ? (table)[(i)] : "?")

static int prepare_event_json(char *buf, int max)
{
    T_TELEM_EVT e;
    if (max < TELEM_JSON_MAX || mbf_telem <= 0 ||
        tk_rcv_mbf(mbf_telem, &e, TMO_POL) != (INT)sizeof(e)) return 0;
    return tm_sprintf((UB*)buf,
        (const UB*)"{\"t\":%u,\"src\":\"%s\",\"evt\":\"%s\",\"v\":%d}",
        (UINT)e.time_ms, NAME(src_name, e.src), NAME(evt_name, e.evt), (INT)e.value);
}

/* Called ONLY by the low-priority status task. The network owner only copies
 * ready packets: no state mutex, JSON formatting or raw-event draining there.
 * Status t/age fields describe capture time, not eventual transmission time. */
EXPORT void telem_net_prepare(void)
{
    static UW last_prepare;
    static int reported_network = -1;
    int connected = network_connected;
    /* Only the low-priority task touches RobotState, once per transition.
     * Retry a failed lock; also covers connection before application startup. */
    if (reported_network != connected &&
        robot_network_status(connected ? TRUE : FALSE) == E_OK)
        reported_network = connected;
    if (!connected) return;
    UW now = robot_now_ms();
    if (now - last_prepare < TELEM_STATUS_PERIOD_MS) return;
    last_prepare = now;
    UW start = in_w(TIMER_TIMERAWL);
    runtime_begin(&runtime_telem, start, 0);
    char buf[TELEM_JSON_MAX];
    /* Discard the previous status before rebuilding; reuse one buffer to keep
     * the status task's 2 KB stack bounded. Only this task produces packets. */
    (void)tk_rcv_mbf(mbf_status_packet, buf, TMO_POL);
    int len = prepare_status_json(buf, sizeof(buf));
    if (len > 0 && tk_snd_mbf(mbf_status_packet, buf, len, TMO_POL) != E_OK)
        drop_event();
    for (unsigned n = 0; n < 4; ++n) {
        len = prepare_event_json(buf, sizeof(buf));
        if (len <= 0) break;
        if (tk_snd_mbf(mbf_event_packet, buf, len, TMO_POL) != E_OK) drop_event();
    }
    runtime_end(&runtime_telem, start, in_w(TIMER_TIMERAWL));
}

static int take_packet(ID id, char *buf, int max, int required)
{
    if (id <= 0 || max < required) return 0;
    int len = tk_rcv_mbf(id, buf, TMO_POL);
    if (len <= 0 || len >= max) return 0;
    buf[len] = 0;
    return len;
}
EXPORT int telem_net_status_json(char *buf, int max)
{
    return take_packet(mbf_status_packet, buf, max, TELEM_JSON_MAX);
}
EXPORT int telem_net_event_json(char *buf, int max)
{
    return take_packet(mbf_event_packet, buf, max, TELEM_EVENT_JSON_MAX);
}
EXPORT void telem_net_publish_failed(void) { ++publish_errors; }
EXPORT unsigned int telem_net_clock_us(void) { return in_w(TIMER_TIMERAWL); }
