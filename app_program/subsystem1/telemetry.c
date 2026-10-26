/* Telemetry (Buddy 1): outbound status/events only. Runs no navigation logic. */
#include "telemetry.h"
#include "telemetry_net.h"
#include "../robot_state.h"

#define TELEM_EVT_SLOTS 32u

typedef struct {
    UW time_ms;
    UB src, evt;
    H value;
} T_TELEM_EVT;

LOCAL ID mbf_telem;
LOCAL volatile UW dropped, sequence;

EXPORT ER telemetry_init(void)
{
    T_CMBF cmbf = {0};
    cmbf.mbfatr = TA_TFIFO;
    cmbf.bufsz = TELEM_EVT_SLOTS * (sizeof(T_TELEM_EVT) + 4u);
    cmbf.maxmsz = sizeof(T_TELEM_EVT);
    mbf_telem = tk_cre_mbf(&cmbf);
    return mbf_telem < E_OK ? mbf_telem : E_OK;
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
