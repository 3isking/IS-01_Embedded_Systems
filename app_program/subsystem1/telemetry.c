/* Telemetry (Buddy 1): outbound status/events only. Runs no navigation logic. */
#include "telemetry.h"
#include "telemetry_net.h"
#include "../robot_state.h"
#include "telemetry_log_buffer.h"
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
        (void)atomic_inc((UW *)&telem_serial_lock_drops);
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

typedef struct {
    UW width_us, narrow_us;
    UH raw;
    UB classification;
} BarcodeEdge;
LOCAL ID mbf_telem, mbf_barcode, mbf_barcode_debug;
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
    cmbf.bufsz = 4u * (33u + 4u);
    cmbf.maxmsz = 33;
    mbf_barcode = tk_cre_mbf(&cmbf);
    if (mbf_barcode < E_OK) return mbf_barcode;
    cmbf.maxmsz = sizeof(BarcodeEdge);
    cmbf.bufsz = 32u * (sizeof(BarcodeEdge) + 4u);
    mbf_barcode_debug = tk_cre_mbf(&cmbf);
    return mbf_barcode_debug < E_OK ? mbf_barcode_debug : E_OK;
}

EXPORT void telem_barcode_edge(UH raw, UW width_us, UW narrow_us, UB classification)
{
    BarcodeEdge e = {width_us, narrow_us, raw, classification};
    if (mbf_barcode_debug <= 0 ||
        tk_snd_mbf(mbf_barcode_debug, &e, sizeof(e), TMO_POL) != E_OK)
        barcode_debug_dropped++;
}

EXPORT void telem_barcode_debug_drain(void)
{
    BarcodeEdge e;
    static UW reported_drops;
    /* Bound console work to eight bar records per second, not per ADC sample. */
    for (unsigned n = 0; n < 8 && mbf_barcode_debug > 0; ++n) {
        if (tk_rcv_mbf(mbf_barcode_debug, &e, TMO_POL) != (INT)sizeof(e)) break;
        const char *kind = e.classification == 'S' ? "SHORT" :
                           e.classification == 'L' ? "LONG" :
                           e.classification == '!' ? "TOO_FAST" : "UNKNOWN";
        tm_printf((UB*)"BC: raw=%u bar=%u us %s narrow=%u us\n",
                  (UINT)e.raw, (UINT)e.width_us, kind, (UINT)e.narrow_us);
    }
    UW drops = barcode_debug_dropped;
    if (drops != reported_drops) {
        tm_printf((UB*)"BC: debug records dropped=%u (rate limited)\n", (UINT)drops);
        reported_drops = drops;
    }
}

EXPORT void telem_barcode(const char *text)
{
    unsigned n = 0;
    while (n < 32 && text[n]) ++n;
    if (!n || text[n] || mbf_barcode <= 0) return;
    if (tk_snd_mbf(mbf_barcode, text, n, TMO_POL) != E_OK) dropped++;
}

EXPORT int telem_net_barcode(char *buf, int max)
{
    if (max < 33 || mbf_barcode <= 0) return 0;
    int n = tk_rcv_mbf(mbf_barcode, buf, TMO_POL);
    return n > 0 ? n : 0;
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
