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
#define TELEM_BARCODE_ADC_QUEUE 125u /* raw ADC batches of 40: 20 s at 250 Hz */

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
LOCAL ID mbf_status_packet, mbf_event_packet, mbf_barcode_packet;
LOCAL ID mbf_barcode_adc, mbf_barcode_adc_packet;
LOCAL ID mbf_barcode_decode, mbf_barcode_decode_packet;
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
    cmbf.bufsz = 16u * ((sizeof(BarcodeRunBatch) + 3u) / 4u * 4u + 4u);
    cmbf.maxmsz = sizeof(BarcodeRunBatch);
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
    if (mbf_event_packet < E_OK) return mbf_event_packet;
    cmbf.maxmsz = TELEM_BARCODE_JSON_MAX;
    cmbf.bufsz = 4u * (TELEM_BARCODE_JSON_MAX + 4u);
    mbf_barcode_packet = tk_cre_mbf(&cmbf);
    if (mbf_barcode_packet < E_OK) return mbf_barcode_packet;
    /* Raw ADC: nothing is formatted or sent until MQTT connects, which took
     * ~16 s after boot on the robot, and a scan in that window was lost from
     * the old 1.6 s queue. 125 batches = 20 s at 250 Hz, ~24 KB of the
     * ~160 KB kernel memory area. The oldest batches are kept; if the queue
     * fills, newer ones are counted as dropped. */
    cmbf.maxmsz = sizeof(BarcodeAdcBatch);
    cmbf.bufsz = TELEM_BARCODE_ADC_QUEUE * ((sizeof(BarcodeAdcBatch) + 3u) / 4u * 4u + 4u);
    mbf_barcode_adc = tk_cre_mbf(&cmbf);
    if (mbf_barcode_adc < E_OK) return mbf_barcode_adc;
    cmbf.maxmsz = TELEM_BARCODE_ADC_JSON_MAX;
    cmbf.bufsz = 2u * TELEM_BARCODE_ADC_PER_TICK * (TELEM_BARCODE_ADC_JSON_MAX + 4u);
    mbf_barcode_adc_packet = tk_cre_mbf(&cmbf);
    if (mbf_barcode_adc_packet < E_OK) return mbf_barcode_adc_packet;
    /* Decoder results: a few batches a second while crossing bars; 16 cover
     * a WiFi stall of several seconds. Frames are never dropped by the line
     * task (it retries), only delayed. */
    cmbf.maxmsz = sizeof(BarcodeDecodeBatch);
    cmbf.bufsz = 16u * ((sizeof(BarcodeDecodeBatch) + 3u) / 4u * 4u + 4u);
    mbf_barcode_decode = tk_cre_mbf(&cmbf);
    if (mbf_barcode_decode < E_OK) return mbf_barcode_decode;
    cmbf.maxmsz = TELEM_BARCODE_DECODE_JSON_MAX;
    cmbf.bufsz = 2u * TELEM_BARCODE_DECODE_PER_TICK * (TELEM_BARCODE_DECODE_JSON_MAX + 4u);
    mbf_barcode_decode_packet = tk_cre_mbf(&cmbf);
    return mbf_barcode_decode_packet < E_OK ? mbf_barcode_decode_packet : E_OK;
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

EXPORT int telem_barcode_runs(const BarcodeRunBatch *batch)
{
    if (!batch->count || batch->count > BARCODE_BATCH_RUNS || mbf_barcode <= 0)
        return 0;
    return tk_snd_mbf(mbf_barcode, batch, sizeof(*batch), TMO_POL) == E_OK;
}

/* Low-priority task only. A pending formatted batch survives packet-queue
 * backpressure. No raw timings are silently discarded by the formatter. */
static void prepare_barcode_json(char *buf)
{
    _Static_assert(160u + 11u * BARCODE_BATCH_RUNS + 3u <= TELEM_BARCODE_JSON_MAX,
                   "worst-case raw timing JSON must fit (tm_sprintf is unbounded)");
    static BarcodeRunBatch batch;
    static int pending;
    for (unsigned n = 0; n < 4; ++n) {
        if (!pending) {
            if (mbf_barcode <= 0 ||
                tk_rcv_mbf(mbf_barcode, &batch, TMO_POL) != (INT)sizeof(batch)) break;
            pending = 1;
        }
        /* Worst case: <160 header bytes + 12 * 11 durations + delimiters.
         * Integers only, fitting TELEM_BARCODE_JSON_MAX even at UINT32_MAX. */
        int len = tm_sprintf((UB*)buf, (const UB*)
            "{\"v\":1,\"stream\":%u,\"seq\":%u,\"dropped\":%u,\"t_us\":%u,\"black\":%u,\"us\":[",
            (UINT)batch.stream, (UINT)batch.first, (UINT)batch.dropped,
            (UINT)batch.time_us, (UINT)batch.black_bits);
        for (unsigned i = 0; i < batch.count; ++i)
            len += tm_sprintf((UB*)buf + len, (const UB*)"%s%u",
                              i ? "," : "", (UINT)batch.width_us[i]);
        buf[len++] = ']';
        buf[len++] = '}';
        if (tk_snd_mbf(mbf_barcode_packet, buf, len, TMO_POL) != E_OK) break;
        pending = 0;
    }
}

EXPORT int telem_barcode_adc(const BarcodeAdcBatch *batch)
{
    if (!batch->count || batch->count > BARCODE_ADC_BATCH || mbf_barcode_adc <= 0)
        return 0;
    return tk_snd_mbf(mbf_barcode_adc, batch, sizeof(*batch), TMO_POL) == E_OK;
}

/* Hex, not decimal lists: 3 characters per 12-bit sample, 2 per time step,
 * 2 per position step (two's complement byte).
 * Written by hand: one tm_sprintf for the header, none per sample. */
static int format_barcode_adc_json(char *buf, const BarcodeAdcBatch *b)
{
    static const char hex[] = "0123456789abcdef";
    int len = tm_sprintf((UB*)buf, (const UB*)
        "{\"v\":2,\"stream\":%u,\"seq\":%u,\"dropped\":%u,\"t_us\":%u,\"tick_us\":%u,"
        "\"w\":%u,\"b\":%u,\"p0\":%d,\"pv\":%u,\"raw\":\"",
        (UINT)b->stream, (UINT)b->first, (UINT)b->dropped, (UINT)b->time_us,
        (UINT)BARCODE_ADC_TICK_US, (UINT)b->white, (UINT)b->black,
        (INT)b->pos0, (UINT)(b->pos_ok ? 1u : 0u));
    for (unsigned i = 0; i < b->count; ++i) {
        unsigned v = b->raw[i] & 0x0FFFu;
        buf[len++] = hex[v >> 8];
        buf[len++] = hex[(v >> 4) & 15u];
        buf[len++] = hex[v & 15u];
    }
    for (const char *s = "\",\"dt\":\""; *s; ++s) buf[len++] = *s;
    for (unsigned i = 0; i < b->count; ++i) {
        buf[len++] = hex[b->dt[i] >> 4];
        buf[len++] = hex[b->dt[i] & 15u];
    }
    for (const char *s = "\",\"dp\":\""; *s; ++s) buf[len++] = *s;
    for (unsigned i = 0; i < b->count; ++i) {
        unsigned p = (uint8_t)b->dp[i];
        buf[len++] = hex[p >> 4];
        buf[len++] = hex[p & 15u];
    }
    buf[len++] = '"';
    buf[len++] = '}';
    return len;
}

/* Low-priority task only. A formatted batch survives packet-queue backpressure. */
static void prepare_barcode_adc_json(char *buf)
{
    /* Header <=175 bytes at every %u/%d's maximum width, two 8-byte field
     * joins, then 7 bytes per sample. */
    _Static_assert(175u + 16u + 7u * BARCODE_ADC_BATCH + 2u < TELEM_BARCODE_ADC_JSON_MAX,
                   "worst-case raw ADC JSON must fit (tm_sprintf is unbounded)");
    static BarcodeAdcBatch batch;
    static int pending;
    for (unsigned n = 0; n < TELEM_BARCODE_ADC_PER_TICK; ++n) {
        if (!pending) {
            if (mbf_barcode_adc <= 0 ||
                tk_rcv_mbf(mbf_barcode_adc, &batch, TMO_POL) != (INT)sizeof(batch)) break;
            pending = 1;
        }
        int len = format_barcode_adc_json(buf, &batch);
        if (tk_snd_mbf(mbf_barcode_adc_packet, buf, len, TMO_POL) != E_OK) break;
        pending = 0;
    }
}

EXPORT int telem_barcode_decode(const BarcodeDecodeBatch *batch)
{
    if ((!batch->count && !batch->has_frame && !batch->has_guess) || batch->count > BARCODE_REPORT_BARS ||
        mbf_barcode_decode <= 0)
        return 0;
    return tk_snd_mbf(mbf_barcode_decode, batch, sizeof(*batch), TMO_POL) == E_OK;
}

/* The robot's own decoding, for display only: bars as [start, end, peak]
 * (absolute wheel positions, left + right counts, same as the ADC stream's
 * p0/dp; peak 0 white .. 1000 black), and a frame when one was read. */
static int format_barcode_decode_json(char *buf, const BarcodeDecodeBatch *b)
{
    int len = tm_sprintf((UB*)buf, (const UB*)
        "{\"v\":1,\"stream\":%u,\"seq\":%u,\"lost\":%u,\"swing\":%d,\"bars\":[",
        (UINT)b->stream, (UINT)b->first, (UINT)b->lost, (INT)b->swing);
    for (unsigned i = 0; i < b->count; ++i)
        len += tm_sprintf((UB*)buf + len, (const UB*)"%s[%d,%d,%d]", i ? "," : "",
                          (INT)b->bars[i].start, (INT)b->bars[i].end, (INT)b->bars[i].peak);
    buf[len++] = ']';
    if (b->has_frame) {
        const BarcodeFrame *f = &b->frame;
        char c = f->character >= 'A' && f->character <= 'Z' ? f->character : '?';
        len += tm_sprintf((UB*)buf + len, (const UB*)
            ",\"frame\":{\"seq\":%u,\"char\":\"%c\",\"dir\":%d,\"fit\":\"%s\",\"err\":%u,"
            "\"narrow16\":%d,\"wide16\":%d,\"start\":%d,\"end\":%d}",
            (UINT)b->frame_seq, c, (INT)(f->direction < 0 ? -1 : 1),
            f->method == BARCODE_FIT_EDGES ? "edges" : f->method == BARCODE_FIT_PULSE ? "pulse" :
                f->method == BARCODE_FIT_GUESS ? "guess" : "peaks",
            (UINT)f->error,
            (INT)f->narrow16, (INT)f->wide16, (INT)f->start, (INT)f->end);
    } else if (b->has_guess) { /* smaller than the mutually exclusive frame object */
        const BarcodeGuess *g = &b->guess;
        len += tm_sprintf((UB*)buf + len, (const UB*)
            ",\"guess\":{\"char\":\"%c\",\"dir\":%d,\"cost\":%u,\"runner\":\"%c\",\"delta\":%u}",
            g->letter, (INT)g->direction, (UINT)g->cost, g->runner, (UINT)g->delta);
    }
    buf[len++] = '}';
    return len;
}

/* Low-priority task only. A formatted batch survives packet-queue backpressure. */
static void prepare_barcode_decode_json(char *buf)
{
    /* At every field's maximum width: header 85 bytes, 33 per bar with its
     * comma, "]" 1, frame object 155, "}" 1, NUL 1 (tm_sprintf is unbounded;
     * test_telemetry_pipeline.c formats this worst case: 505 bytes). */
    _Static_assert(85u + 33u * BARCODE_REPORT_BARS + 1u + 155u + 1u + 1u <= TELEM_BARCODE_DECODE_JSON_MAX,
                   "worst-case decoder JSON must fit");
    static BarcodeDecodeBatch batch;
    static int pending;
    for (unsigned n = 0; n < TELEM_BARCODE_DECODE_PER_TICK; ++n) {
        if (!pending) {
            if (mbf_barcode_decode <= 0 ||
                tk_rcv_mbf(mbf_barcode_decode, &batch, TMO_POL) != (INT)sizeof(batch)) break;
            pending = 1;
        }
        int len = format_barcode_decode_json(buf, &batch);
        if (tk_snd_mbf(mbf_barcode_decode_packet, buf, len, TMO_POL) != E_OK) break;
        pending = 0;
    }
}

EXPORT void telem_barcode_debug_drain(void)
{
    BarcodeDebug e;
    static UW reported_drops;
    /* Bound console work; drop debug records rather than block acquisition. */
    for (unsigned n = 0; n < 8 && mbf_barcode_debug > 0; ++n) {
        if (tk_rcv_mbf(mbf_barcode_debug, &e, TMO_POL) != (INT)sizeof(e)) break;
        /* Status records remain quiet; timings have their own MQTT queue. */
        if (e.kind == BARCODE_DEBUG_EDGE) {
            tm_printf((UB*)"BC: t=%u ms ended_%s=%u us\n",
                      (UINT)(e.time_us / 1000u), e.black_now ? "white" : "black",
                      (UINT)e.width_us);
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
        "\"range\":{\"cm\":%u,\"st\":%u,\"age\":%u,\"width_cm\":%d,\"clipped\":%u},"
        "\"duty\":[%d,%d],\"odo\":{\"valid\":%u,\"mm\":%d,\"mm_s\":%d},"
        "\"hump\":{\"st\":%u,\"flags\":%u,\"pitch\":%d,\"h\":%u,\"peak\":%u,\"max\":%u},"
        "\"ctl\":{\"gap_max\":%u,\"miss\":%u,\"encoder_fb\":%u,\"ir_test\":%u},\"drop\":%u,"
        "\"route\":[%u,%u,%u,%u]}",
        (UINT)sequence++, (UINT)now, (UINT)s.mode, (UINT)s.faults, (UINT)s.stop_latched,
        (UINT)s.line.state, (INT)s.line.error, (UINT)(now - s.line.timestamp_ms),
        (UINT)s.range.distance_cm, (UINT)s.range.state, (UINT)(now - s.range.timestamp_ms),
        s.obstacle.width_cm ? (INT)s.obstacle.measured_width_cm : -1, (UINT)s.obstacle.width_clipped,
        (INT)s.motor.left_duty, (INT)s.motor.right_duty, (UINT)s.motor.measured_valid,
        (INT)s.motor.distance_mm, (INT)s.motor.speed_mm_s,
        (UINT)s.terrain.state, (UINT)s.terrain.flags, (INT)s.terrain.pitch_cdeg,
        (UINT)s.terrain.height_mm, (UINT)s.terrain.peak_mm, (UINT)s.terrain.max_peak_mm,
        (UINT)s.motor_gap_max_ms, (UINT)s.motor_missed_deadlines,
        (UINT)ROBOT_ENCODER_FEEDBACK_ENABLE, (UINT)APP_IR_JUNCTION, (UINT)(dropped + publish_errors),
        (UINT)s.line.barcode_char, (UINT)s.motor.route.character,
        (UINT)s.motor.route.action, (UINT)s.motor.route.stage);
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
    _Static_assert(TELEM_BARCODE_JSON_MAX <= TELEM_JSON_MAX, "barcode scratch buffer");
    _Static_assert(TELEM_BARCODE_ADC_JSON_MAX <= TELEM_JSON_MAX, "ADC scratch buffer");
    _Static_assert(TELEM_BARCODE_DECODE_JSON_MAX <= TELEM_JSON_MAX, "decoder scratch buffer");
    prepare_barcode_decode_json(buf);
    prepare_barcode_json(buf);
    prepare_barcode_adc_json(buf);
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
EXPORT int telem_net_barcode(char *buf, int max)
{
    return take_packet(mbf_barcode_packet, buf, max, TELEM_BARCODE_JSON_MAX);
}
EXPORT int telem_net_barcode_adc(char *buf, int max)
{
    return take_packet(mbf_barcode_adc_packet, buf, max, TELEM_BARCODE_ADC_JSON_MAX);
}
EXPORT int telem_net_barcode_decode(char *buf, int max)
{
    return take_packet(mbf_barcode_decode_packet, buf, max, TELEM_BARCODE_DECODE_JSON_MAX);
}
EXPORT void telem_net_publish_failed(void) { ++publish_errors; }
EXPORT unsigned int telem_net_clock_us(void) { return in_w(TIMER_TIMERAWL); }
