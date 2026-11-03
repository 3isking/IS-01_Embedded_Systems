/* Host tests for real RobotState stop flags + the real recovery policy. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#define APP_H

typedef int ID;
typedef int ER;
typedef int BOOL;
typedef uint8_t UB;
typedef uint32_t UW;
typedef unsigned int UINT;
typedef struct { UW lo; } SYSTIM;
typedef struct { UINT mtxatr; int ceilpri; } T_CMTX;
typedef struct { UINT flgatr; } T_CFLG;
typedef struct { UINT flgptn; } T_RFLG;
#define FALSE 0
#define TRUE 1
#define E_OK 0
#define E_OBJ (-1)
#define E_PAR (-2)
#define TA_CEILING 1
#define TA_TFIFO 1
#define TA_WMUL 2
#define TSK_SELF 0
#define CNF_TIMER_PERIOD 10
#define DI(saved) do { (saved) = 0; } while (0)
#define EI(saved) ((void)(saved))

static UINT flags;
static unsigned clear_calls;
static BOOL fail_clear;
static void (*clear_hook)(void);
static UW clock_ms;
static BOOL fail_lock;
static ER tk_get_otm(SYSTIM *t) { t->lo = clock_ms; return E_OK; }
static ER tk_slp_tsk(UW delay) { (void)delay; return E_OK; }
static ER tk_dly_tsk(UW delay) { (void)delay; return E_OK; }
static ER tk_can_wup(ID task) { (void)task; return E_OK; }
static ID tk_cre_flg(T_CFLG *f) { (void)f; flags = 0; return 1; }
static ID tk_cre_mtx(T_CMTX *m) { (void)m; return 2; }
static ER tk_set_flg(ID id, UINT bits) { (void)id; flags |= bits; return E_OK; }
static ER tk_clr_flg(ID id, UINT mask) {
    (void)id; ++clear_calls;
    if (fail_clear) return -1;
    flags &= mask;
    if (clear_hook) clear_hook();
    return E_OK;
}
static ER tk_ref_flg(ID id, T_RFLG *out) { (void)id; out->flgptn = flags; return E_OK; }
static ID tk_get_tid(void) { return 1; }
static ER tk_wup_tsk(ID id) { (void)id; return E_OK; }
static ER tk_loc_mtx(ID id, int wait) { (void)id; (void)wait; return fail_lock ? -1 : E_OK; }
static ER tk_unl_mtx(ID id) { (void)id; return E_OK; }

#include "../../app_program/robot_state.c"
#include "../../app_program/robot_config.h"

#if ROBOT_ULTRASONIC_STOP_ENABLE
static void concurrent_line_request(void) { robot_request_stop(ROBOT_FAULT_LINE); }
int main(void)
{
    assert(robot_state_init() == E_OK);
    robot_set_armed();
    RobotRange range = {0, 0, ROBOT_RANGE_FAULT, 1};
    RobotLine line = {.state = ROBOT_LINE_FAULT};
    assert(robot_publish_range(&range) == E_OK);
    assert(robot_publish_line(&line) == E_OK);
    robot_request_stop(ROBOT_FAULT_SYSTEM);
    assert(robot_stop_latched() == (ROBOT_SENSOR_FAULTS | ROBOT_FAULT_SYSTEM));

    /* Clearing one sensor must not clear another sensor or any hard fault. */
    range = (RobotRange){0, 20, ROBOT_RANGE_BLOCKED, 0};
    assert(robot_publish_range(&range) == E_OK);
    assert(robot_range_blocked());
    assert(robot_stop_latched() & ROBOT_FAULT_RANGE); /* BLOCKED cannot recover */
    range = (RobotRange){0, 100, ROBOT_RANGE_CLEAR, 0};
    fail_lock = TRUE;
    assert(robot_publish_range(&range) < E_OK);
    assert(robot_stop_latched() & ROBOT_FAULT_RANGE); /* unpublished != healthy */
    fail_lock = FALSE;
    assert(robot_publish_range(&range) == E_OK);
    assert(robot_stop_latched() == (ROBOT_FAULT_LINE | ROBOT_FAULT_SYSTEM));
    assert(!robot_range_blocked());
    line.state = ROBOT_LINE_AMBIGUOUS;
    assert(robot_publish_line(&line) == E_OK);
    assert(robot_stop_latched() & ROBOT_FAULT_LINE);
    line.state = ROBOT_LINE_FOUND;
    assert(robot_publish_line(&line) == E_OK);
    assert(robot_stop_latched() == ROBOT_FAULT_SYSTEM);
    unsigned cleared = clear_calls;
    for (unsigned i = 0; i < 100; ++i) {
        assert(robot_publish_line(&line) == E_OK);
        assert(robot_publish_range(&range) == E_OK);
    }
    assert(clear_calls == cleared); /* healthy hot path performs no flag clears */
    robot_request_stop(ROBOT_FAULT_LINE);
    assert(robot_publish_line(&line) == E_OK);
    assert(clear_calls == cleared + 1 && robot_stop_latched() == ROBOT_FAULT_SYSTEM);
    robot_request_stop(ROBOT_FAULT_LINE);
    fail_clear = TRUE;
    assert(robot_publish_line(&line) == E_OK);
    assert(robot_stop_latched() & ROBOT_FAULT_LINE);
    fail_clear = FALSE;
    assert(robot_publish_line(&line) == E_OK);
    assert(robot_stop_latched() == ROBOT_FAULT_SYSTEM);
    robot_request_stop(ROBOT_FAULT_LINE);
    clear_hook = concurrent_line_request;
    assert(robot_publish_line(&line) == E_OK);
    assert(robot_stop_latched() & ROBOT_FAULT_LINE);
    clear_hook = NULL;
    assert(robot_publish_line(&line) == E_OK);
    assert(robot_stop_latched() == ROBOT_FAULT_SYSTEM); /* new request was not lost */

    /* Simulate a new run's flags, then a real range fault followed by healthy
     * publishers and motor iterations. Sensor history must not be fed back
     * into the shared event flag by the motor task. */
    flags = 0;
    RobotControl control = {.started = true};
    range = (RobotRange){0, 0, ROBOT_RANGE_FAULT, 1};
    assert(robot_publish_range(&range) == E_OK);
    RobotSnapshot snapshot;
    assert(robot_snapshot(&snapshot) == E_OK);
    RobotDecision d = robot_control_step(&control, &snapshot, 0, true);
    assert(d.mode == ROBOT_FAULT_STOP && (control.latched & ROBOT_FAULT_RANGE));
    for (clock_ms = 10; clock_ms <= ROBOT_SENSOR_RECOVERY_MS + 20; clock_ms += 10) {
        line.timestamp_ms = clock_ms;
        assert(robot_publish_line(&line) == E_OK);
        if ((clock_ms - 10) % 70 == 0)
            range = (RobotRange){clock_ms, 100, ROBOT_RANGE_CLEAR, 0};
        assert(robot_publish_range(&range) == E_OK);
        assert(robot_snapshot(&snapshot) == E_OK);
        d = robot_control_step(&control, &snapshot, clock_ms, true);
        UB permanent = d.stop_causes & (UB)~ROBOT_SENSOR_FAULTS;
        if (permanent) robot_request_stop(permanent);
        assert(robot_stop_latched() == 0);
        if (clock_ms < ROBOT_SENSOR_RECOVERY_MS + 10)
            assert(d.mode == ROBOT_FAULT_STOP && !d.left_duty && !d.right_duty);
    }
    assert(!control.latched && d.mode == ROBOT_FOLLOWING && d.left_duty > 0);
    /* A new bad update immediately reasserts the final pre-PWM stop check. */
    range = (RobotRange){clock_ms, 0, ROBOT_RANGE_FAULT, 5};
    assert(robot_publish_range(&range) == E_OK);
    assert(robot_stop_latched() & ROBOT_FAULT_RANGE);
    puts("Sensor stop flag / recovery integration tests passed.");
    return 0;
}
#else
int main(void)
{
    assert(robot_state_init() == E_OK);
    robot_set_armed();
    RobotControl control = {0};
    RobotLine line = {.state = ROBOT_LINE_FOUND};
    RobotRange range = {0, 0, ROBOT_RANGE_FAULT, 5};
    assert(robot_publish_range(&range) == E_OK);
    assert(robot_stop_latched() == 0);
    RobotSnapshot snapshot;
    RobotDecision d = {0};

    /* Startup succeeds even with a completely failed, stale range sensor. */
    for (clock_ms = 0; clock_ms <= ROBOT_START_DWELL_MS; clock_ms += 10) {
        line.timestamp_ms = clock_ms;
        assert(robot_publish_line(&line) == E_OK);
        assert(robot_snapshot(&snapshot) == E_OK);
        d = robot_control_step(&control, &snapshot, clock_ms, true);
    }
    assert(control.started && d.mode == ROBOT_FOLLOWING && d.left_duty > 0);
    assert(snapshot.range.state == ROBOT_RANGE_FAULT && snapshot.range.error == 5);
    assert(snapshot.faults & ROBOT_FAULT_RANGE); /* real telemetry is preserved */

    /* Neither BLOCKED/INIT/fault/stale data nor old range latch history stops. */
    for (unsigned state = ROBOT_RANGE_INIT; state <= ROBOT_RANGE_FAULT; ++state) {
        range = (RobotRange){0, state == ROBOT_RANGE_BLOCKED ? 10 : 0, state, 0};
        assert(robot_publish_range(&range) == E_OK);
        assert(!robot_range_blocked() && !robot_stop_latched());
        control.latched |= ROBOT_FAULT_RANGE;
        line.timestamp_ms = ++clock_ms;
        assert(robot_publish_line(&line) == E_OK);
        assert(robot_snapshot(&snapshot) == E_OK);
        snapshot.stop_latched |= ROBOT_FAULT_RANGE;
        d = robot_control_step(&control, &snapshot, clock_ms, true);
        assert(d.mode == ROBOT_FOLLOWING && d.left_duty > 0 && !control.latched);
        assert(snapshot.range.state == state); /* policy must not fake telemetry */
    }

    /* Line faults still stop, and can recover without fresh ultrasonic data. */
    line.state = ROBOT_LINE_FAULT;
    assert(robot_publish_line(&line) == E_OK);
    assert(robot_stop_latched() == ROBOT_FAULT_LINE);
    assert(robot_snapshot(&snapshot) == E_OK);
    assert(robot_control_step(&control, &snapshot, clock_ms, true).mode == ROBOT_FAULT_STOP);
    line.state = ROBOT_LINE_FOUND;
    UW start = clock_ms + 10;
    for (clock_ms = start; clock_ms <= start + ROBOT_SENSOR_RECOVERY_MS + 10; clock_ms += 10) {
        line.timestamp_ms = clock_ms;
        assert(robot_publish_line(&line) == E_OK);
        assert(robot_snapshot(&snapshot) == E_OK);
        d = robot_control_step(&control, &snapshot, clock_ms, true);
        if (clock_ms < start + ROBOT_SENSOR_RECOVERY_MS)
            assert(d.mode == ROBOT_FAULT_STOP && !d.left_duty && !d.right_duty);
    }
    assert(d.mode == ROBOT_FOLLOWING && d.left_duty > 0 && !control.latched);
    assert(robot_control_step(&control, &snapshot, clock_ms, false).mode == ROBOT_DISARMED);

    robot_request_stop(ROBOT_FAULT_RANGE | ROBOT_FAULT_MOTOR);
    assert(robot_stop_latched() == ROBOT_FAULT_MOTOR);
    assert(robot_snapshot(&snapshot) == E_OK);
    assert(robot_control_step(&control, &snapshot, clock_ms, true).mode == ROBOT_FAULT_STOP);
    puts("Ultrasonic bypass tests passed (startup, stop flags, obstacle hold, recovery, real telemetry).");
    return 0;
}
#endif
