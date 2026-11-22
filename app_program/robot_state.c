#include "robot_state.h"
#include "robot_config.h"
#if TK_SUPPORT_SMP
#include <tk/smp.h>
#endif

static ID state_mutex, stop_flag;
static volatile ID motor_task_id;
static volatile BOOL armed; /* sensor-triggered latches apply only once running */
static volatile BOOL range_blocked;
static volatile BOOL scan_active;
static volatile BOOL uturn_pivot;
static volatile BOOL bypass_active;
static RobotSnapshot state;
/* Healthy samples normally have nothing to withdraw. Avoid a kernel event-
 * flag clear on every 2 ms acquisition; track requests only on rare faults.
 * Updates are atomic across cores, and claims happen BEFORE flag withdrawal
 * so a concurrent new request remains pending for a subsequent healthy update. */
static volatile UW sensor_requests;

static void mark_sensor_request(UW bits)
{
    bits &= ROBOT_SENSOR_FAULTS;
    if (!bits) return;
#if TK_SUPPORT_SMP
    atomic_bitset((UW *)&sensor_requests, bits);
#else
    UINT intsts;
    DI(intsts);
    sensor_requests |= bits;
    EI(intsts);
#endif
}

static void withdraw_sensor_request(UB bit)
{
    if (!(sensor_requests & bit)) return;
#if TK_SUPPORT_SMP
    atomic_bitclr((UW *)&sensor_requests, bit);
#else
    UINT intsts;
    DI(intsts);
    sensor_requests &= (UW)~bit;
    EI(intsts);
#endif
    if (tk_clr_flg(stop_flag, (UINT)~bit) < E_OK)
        mark_sensor_request(bit); /* retry after an unsuccessful withdrawal */
}

UW robot_now_ms(void)
{
    SYSTIM now;
    tk_get_otm(&now);
    return now.lo;
}

void robot_wait_period(UW start, UW period, BOOL interruptible)
{
    UW elapsed = robot_now_ms() - start;
    UW remaining = elapsed < period ? period - elapsed : 0;
    /* The kernel adds a tick to relative delays. Never request zero (no yield). */
    UW delay = remaining > CNF_TIMER_PERIOD ? remaining - CNF_TIMER_PERIOD : 1;
    if (interruptible) {
        tk_slp_tsk(delay);     /* stop requests wake the motor task early */
        tk_can_wup(TSK_SELF);  /* stop is latched in a flag; drop queued wakeups */
    } else tk_dly_tsk(delay);
}

ER robot_state_init(void)
{
    T_CMTX m = {0};
    T_CFLG f = {0};
    m.mtxatr = TA_CEILING;
    m.ceilpri = 1; /* ~1 us copy only; prevent USB/WiFi preemption while held */
    state = (RobotSnapshot){.mode = ROBOT_INITIALISING,
        .faults = ROBOT_FAULT_NETWORK | ROBOT_FAULT_TERRAIN};
    range_blocked = FALSE;
    scan_active = FALSE;
    uturn_pivot = FALSE;
    bypass_active = FALSE;
    sensor_requests = 0;
    f.flgatr = TA_TFIFO | TA_WMUL;
    stop_flag = tk_cre_flg(&f);
    if (stop_flag < E_OK) return stop_flag;
    state_mutex = tk_cre_mtx(&m);
    return state_mutex < E_OK ? state_mutex : E_OK;
}

void robot_set_motor_task(ID tid) { motor_task_id = tid; }
void robot_set_armed(void) { armed = TRUE; }
BOOL robot_scan_active(void) { return scan_active; }
void robot_scan_begin(void)
{
    scan_active = TRUE;
    ID tid = motor_task_id;
    if (tid > 0 && tid != tk_get_tid()) tk_wup_tsk(tid);
}
void robot_scan_end(void) { scan_active = FALSE; }
BOOL robot_uturn_pivot_active(void) { return uturn_pivot; }
void robot_uturn_pivot_set(BOOL active) { uturn_pivot = active; }
BOOL robot_bypass_active(void) { return bypass_active; }
void robot_bypass_set(BOOL active) { bypass_active = active; }

void robot_request_stop(UB cause)
{
#if !ROBOT_ULTRASONIC_STOP_ENABLE
    cause &= (UB)~ROBOT_FAULT_RANGE;
#endif
    if (!cause) return;
    if (stop_flag > 0) {
        tk_set_flg(stop_flag, cause);
        mark_sensor_request(cause);
    }
    ID tid = motor_task_id;
    if (tid > 0 && tid != tk_get_tid()) tk_wup_tsk(tid);
}

static ER lock_state(void)
{
    /* Wait up to 1 tick so simultaneous SMP 10 ms wakeups do not spuriously
     * fail with E_TMOUT while the other core copies RobotSnapshot. */
    return state_mutex > 0 ? tk_loc_mtx(state_mutex, 1) : E_OBJ;
}
UB robot_stop_latched(void)
{
    T_RFLG flags;
    if (stop_flag <= 0 || tk_ref_flg(stop_flag, &flags) < E_OK)
        return ROBOT_FAULT_SYSTEM;
    return (UB)flags.flgptn;
}
BOOL robot_range_blocked(void)
{
    return ROBOT_ULTRASONIC_STOP_ENABLE && range_blocked;
}
static void fault(UB mask, BOOL bad)
{
    /* Only called while Mstate is held. Never overwrite another owner's bit. */
    state.faults = (state.faults & ~mask) | (bad ? mask : 0);
}
ER robot_snapshot(RobotSnapshot *out)
{
    if (!out) return E_PAR;
    ER er = lock_state();
    if (er < E_OK) return er;
    *out = state;
    tk_unl_mtx(state_mutex);
    T_RFLG flags;
    er = tk_ref_flg(stop_flag, &flags);
    if (er < E_OK) return er;
    out->stop_latched = (UB)flags.flgptn;
    return E_OK;
}
ER robot_publish_line(const RobotLine *line)
{
    if (!line) return E_PAR;
    if (armed && line->state == ROBOT_LINE_FAULT) robot_request_stop(ROBOT_FAULT_LINE);
    ER er = lock_state();
    if (er < E_OK) return er; /* old timestamp ages out; never block acquisition */
    state.line = *line;
    fault(ROBOT_FAULT_LINE, line->state == ROBOT_LINE_FAULT ||
                           line->state == ROBOT_LINE_AMBIGUOUS);
    tk_unl_mtx(state_mutex);
    /* Only this sensor's publisher withdraws its request. The controller
     * still holds zero output until the combined healthy-data dwell passes. */
    if (line->state == ROBOT_LINE_FOUND)
        withdraw_sensor_request(ROBOT_FAULT_LINE);
    return E_OK;
}
ER robot_publish_range(const RobotRange *range)
{
    if (!range) return E_PAR;
    /* Invalid range requests an immediate stop. Only healthy CLEAR data
     * withdraws this sensor's request; controller recovery adds a dwell. */
    BOOL bad = range->error || !range->distance_cm ||
               range->state == ROBOT_RANGE_FAULT;
    if (armed && bad)
        robot_request_stop(ROBOT_FAULT_RANGE);
    ER er = lock_state();
    if (er < E_OK) return er;
    state.range = *range;
    fault(ROBOT_FAULT_RANGE, bad);
    range_blocked = !bad && range->state == ROBOT_RANGE_BLOCKED;
    tk_unl_mtx(state_mutex);
    if (!bad && range->state == ROBOT_RANGE_CLEAR)
        withdraw_sensor_request(ROBOT_FAULT_RANGE);
    if (armed && range_blocked) {
        ID tid = motor_task_id;
        if (tid > 0 && tid != tk_get_tid()) tk_wup_tsk(tid);
    }
    return E_OK;
}
ER robot_publish_terrain(const TerrainTelemetry *terrain)
{
    if (!terrain) return E_PAR;
    ER er = lock_state();
    if (er < E_OK) return er;
    state.terrain = *terrain;
    fault(ROBOT_FAULT_TERRAIN, !(terrain->flags & TERRAIN_VALID));
    tk_unl_mtx(state_mutex);
    return E_OK;
}
ER robot_publish_obstacle(const RobotObstacle *obstacle)
{
    if (!obstacle) return E_PAR;
    ER er = lock_state();
    if (er < E_OK) return er;
    state.obstacle = *obstacle; /* decision record only: never clears a hold */
    tk_unl_mtx(state_mutex);
    return E_OK;
}
ER robot_publish_motor(const RobotMotor *motor, UB mode, UW max_gap, UW misses)
{
    if (!motor) return E_PAR;
    ER er = lock_state();
    if (er < E_OK) return er;
    state.motor = *motor;
    state.mode = mode;
    state.motor_gap_max_ms = max_gap;
    state.motor_missed_deadlines = misses;
    tk_unl_mtx(state_mutex);
    return E_OK;
}
ER robot_network_status(BOOL connected)
{
    ER er = lock_state();
    if (er < E_OK) return er;
    fault(ROBOT_FAULT_NETWORK, !connected);
    tk_unl_mtx(state_mutex);
    return E_OK;
}
