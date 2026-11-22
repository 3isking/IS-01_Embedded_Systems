/* Execute the REAL motor task and policy with fake sensor/driver/kernel APIs.
 * Both feedback settings are compiled: bypass must not erase other stop paths
 * or fabricate valid odometry. No physical GPIO/PWM is accessed by this test. */
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <tk/tkernel.h>
#define CNF_TIMER_PERIOD 1u
#define GPIO_MODE_IN 0u
#define GPIO_PDE 1u
#define GPIO_PUE 2u
#define GPIO(pin) (pin)
static inline void gpio_set_pin(UINT pin, UINT mode) { (void)pin; (void)mode; }
static inline void clr_w(UW pin, UW bits) { (void)pin; (void)bits; }
static inline void set_w(UW pin, UW bits) { (void)pin; (void)bits; }
static inline UINT gpio_get_val(UINT pin) { (void)pin; return 1; }
ID tk_get_tid(void) { return 1; }
void tk_ext_tsk(void);
#include "../../app_program/robot_state.h"
#include "../../app_program/robot_config.h"
#include "../../app_program/subsystem2/drv_encoder.h"
#include "../../app_program/subsystem2/drv_motor.h"
#include "../../app_program/subsystem2/motor_config.h"
#include "../../app_program/subsystem1/diagnostics.h"
#include "../../app_program/subsystem1/telemetry.h"
#include "../../app_program/runtime_stats.h"
#include "../../app_program/subsystem2/obstacle_bypass.h"

enum { INVALID_ENCODER, INVALID_AT_BOOT, TURN_INVALID, STALL_ENCODER, REVERSE_ENCODER,
       BLOCKED_RANGE, BAD_RANGE, STALE_RANGE, BAD_LINE, STALE_LINE,
       SYSTEM_STOP, CONTROL_GAP, DRIVER_REJECT,
       SNAPSHOT_ONCE, SNAPSHOT_RECOVER, SNAPSHOT_TIMEOUT, SNAPSHOT_THEN_CAPTURE,
       BYPASS_LEFT, BYPASS_OFF_LINE };
/* BYPASS_LEFT: simulated wheels (counts follow commanded duty) */
static W sim_left, sim_right;
static unsigned bypass_phases[16], bypass_phase_n;
static bool saw_pivot_left_while_blocked, bypass_flag;
static uint8_t last_bypass_phase;
static W align_right0;
static UW done_ms;
static bool moved_while_off_line, handover_steered, handover_checked;
static unsigned scenario, movement_calls, bypass_notices;
static UW clock_ms;
static UB stop_bits, published_mode;
static RobotMotor published;
static int physical_left, physical_right;
static jmp_buf task_done;
UW in_w(UW address) { assert(address == TIMER_TIMERAWL); return clock_ms * 1000u; }
UW robot_now_ms(void) { return clock_ms; }
void fault_restart_init(void) {}
void fault_restart_poll(bool eligible, bool moving)
{
    assert(!(eligible && moving));
    if (moving) assert(physical_left || physical_right);
    if (eligible) {
        assert(!physical_left && !physical_right);
        assert(stop_bits && published_mode == ROBOT_FAULT_STOP);
    }
}
bool motor_claim_owner(void) { return true; }
void robot_set_motor_task(ID id) { assert(id == 1); }
void robot_set_armed(void) {}
void robot_request_stop(UB cause) { stop_bits |= cause; }
UB robot_stop_latched(void) { return stop_bits; }
BOOL robot_scan_active(void) { return FALSE; }
void robot_uturn_pivot_set(BOOL active) { (void)active; }
BOOL robot_bypass_active(void) { return bypass_flag; }
void robot_bypass_set(BOOL active) { bypass_flag = active; }
void motor_stop(void) { physical_left = physical_right = 0; }
bool motor_run_for(float left, float right, uint32_t ms)
{
    assert(ms == ROBOT_CONTROL_MAX_GAP_MS);
    ++movement_calls;
    if (scenario == DRIVER_REJECT && clock_ms >= 700) return false;
    physical_left = (int)left; physical_right = (int)right;
    if (scenario == BYPASS_LEFT && clock_ms < 1000 && left < 0 && right > 0)
        saw_pivot_left_while_blocked = true;
    if (scenario == BYPASS_OFF_LINE && clock_ms >= 3600 && clock_ms < 5000 && (left || right))
        moved_while_off_line = true;
    /* First following tick after ALIGN, tape under a sensor: must turn. */
    if (scenario == BYPASS_LEFT && last_bypass_phase == BP_DONE && !handover_checked) {
        handover_checked = true;
        handover_steered = left != right;
    }
    return true;
}
void encoder_read(EncoderReading *out)
{
    bool invalid = scenario == INVALID_AT_BOOT ||
                   ((scenario == INVALID_ENCODER || scenario == TURN_INVALID ||
                    scenario == BLOCKED_RANGE || scenario == BAD_RANGE ||
                    scenario == STALE_RANGE || scenario == BAD_LINE || scenario == STALE_LINE ||
                    scenario == SYSTEM_STOP || scenario == CONTROL_GAP ||
                    scenario == DRIVER_REJECT) && clock_ms >= 600);
    *out = (EncoderReading){.valid = !invalid, .left_invalid = invalid};
    if (scenario == REVERSE_ENCODER && clock_ms >= 600) {
        out->left_count = -(W)(clock_ms - 600);
        out->right_count = (W)(clock_ms - 600);
    }
    if ((scenario >= SNAPSHOT_ONCE && scenario <= SNAPSHOT_THEN_CAPTURE)) {
        *out = (EncoderReading){.valid = TRUE, .read_status = ENCODER_READ_OK,
            .left_count = (W)(clock_ms * 2u), .right_count = (W)(clock_ms * 2u)};
        bool busy = clock_ms >= 700 &&
            ((scenario == SNAPSHOT_ONCE || scenario == SNAPSHOT_THEN_CAPTURE) ? clock_ms < 710 :
             scenario == SNAPSHOT_RECOVER ? clock_ms < 750 : clock_ms < 770);
        if (busy) *out = (EncoderReading){.read_status = ENCODER_READ_SNAPSHOT_BUSY};
        if (scenario == SNAPSHOT_THEN_CAPTURE && clock_ms >= 710)
            *out = (EncoderReading){.read_status = ENCODER_READ_CAPTURE_INVALID, .left_invalid = 1};
    }
    if (scenario >= BYPASS_LEFT) {
        sim_left += physical_left * 3;     /* ~33 cm/s at 16% */
        sim_right += physical_right * 3;
        *out = (EncoderReading){.valid = TRUE, .read_status = ENCODER_READ_OK,
                                .left_count = sim_left, .right_count = sim_right};
    }
    /* STALL_ENCODER intentionally returns valid but stationary counts. */
}
BOOL encoder_capture_fault(unsigned wheel, EncoderCaptureFault *out)
{
    (void)wheel; (void)out; return FALSE;
}
BOOL diagnostic_send(const RobotDiagnostic *r)
{
    if (r->kind == DIAG_ENCODER_BYPASS) ++bypass_notices;
    if (r->kind == DIAG_OBSTACLE_BYPASS && bypass_phase_n < 16) {
        bypass_phases[bypass_phase_n++] = (unsigned)r->data.value[0];
        last_bypass_phase = (uint8_t)r->data.value[0];
        if (last_bypass_phase == BP_ALIGN) align_right0 = sim_right;
        if (last_bypass_phase == BP_DONE) done_ms = clock_ms;
    }
    return TRUE;
}
void telem_log(UB source, UB event, H value) { (void)source; (void)event; (void)value; }
ER robot_snapshot(RobotSnapshot *out)
{
    *out = (RobotSnapshot){
        .line = {.timestamp_ms = clock_ms, .state = ROBOT_LINE_FOUND},
        .range = {.timestamp_ms = clock_ms, .distance_cm = 100, .state = ROBOT_RANGE_CLEAR},
        .stop_latched = stop_bits};
    if (clock_ms >= 700) {
        if (scenario == TURN_INVALID) out->line.error = 1000;
        if (scenario == BLOCKED_RANGE) {
            out->range.state = ROBOT_RANGE_BLOCKED;
            out->range.distance_cm = 10;
        }
        if (scenario == BAD_RANGE) {
            out->range.state = ROBOT_RANGE_FAULT;
            out->range.error = 1;
            out->range.distance_cm = 0;
        }
        if (scenario == STALE_RANGE) out->range.timestamp_ms = clock_ms - 1000u;
        if (scenario == BAD_LINE) out->line.state = ROBOT_LINE_FAULT;
        if (scenario == STALE_LINE) out->line.timestamp_ms = clock_ms - 1000u;
        if (scenario == SYSTEM_STOP) out->stop_latched |= ROBOT_FAULT_SYSTEM;
        if (scenario >= BYPASS_LEFT) {
            /* Bottle ahead until the car has turned away from it. OFF_LINE:
             * something blocks the first leg for 2.4 s -> abort beside the line. */
            if (clock_ms < 1000 ||
                (scenario == BYPASS_OFF_LINE && clock_ms >= 1100 && clock_ms < 3500)) {
                out->range.state = ROBOT_RANGE_BLOCKED;
                out->range.distance_cm = 15;
            }
            /* As on hardware: forward pings paused during the ~2 s servo
             * scan, so the range is stale when the decision arrives. */
            if (clock_ms < 850) out->range.timestamp_ms = clock_ms - 2000u;
            out->obstacle = (RobotObstacle){.timestamp_ms = 700, .count = 1,
                .side = 1, .why = 0, .closest_cm = 15, .width_cm = 9,
                .clear_left_cm = 510, .clear_right_cm = 10, .shift_cm = 18};
            /* Line search leg: a steering sensor reaches the tape and stays
             * on it while crossing. During ALIGN (left pivot: right wheel
             * forward) the tape passes under one sensor, then lies between. */
            if (scenario == BYPASS_LEFT &&
                (last_bypass_phase == BP_LEG_IN || last_bypass_phase == BP_CROSS))
                out->line.error = 1000;
            /* OFF_LINE: both sensors white (looks "centred") until someone
             * puts a sensor back on the tape at 5 s. */
            if (scenario == BYPASS_OFF_LINE && clock_ms >= 5000) out->line.error = 1000;
            if (last_bypass_phase == BP_ALIGN) {
                W turned = sim_right - align_right0;
                if (turned >= 150 && turned < 250) out->line.error = -1000;
            }
            /* The tape stays under that sensor as following begins. */
            if (scenario == BYPASS_LEFT && last_bypass_phase == BP_DONE &&
                clock_ms - done_ms < 100) out->line.error = -1000;
        }
    }
    return E_OK;
}
BOOL robot_range_blocked(void)
{
    return (scenario == BLOCKED_RANGE && clock_ms >= 700) ||
           (scenario >= BYPASS_LEFT && clock_ms >= 700 && clock_ms < 1000) ||
           (scenario == BYPASS_OFF_LINE && clock_ms >= 1100 && clock_ms < 3500);
}
ER robot_publish_motor(const RobotMotor *motor, UB mode, UW gap, UW misses)
{
    (void)gap; (void)misses;
    published = *motor;
    published_mode = mode;
    assert(physical_left == motor->left_duty && physical_right == motor->right_duty);
#if ROBOT_ENCODER_FEEDBACK_ENABLE && !APP_TEST
    if ((scenario >= SNAPSHOT_ONCE && scenario <= SNAPSHOT_THEN_CAPTURE) && clock_ms >= 700) {
        bool busy = (scenario == SNAPSHOT_ONCE || scenario == SNAPSHOT_THEN_CAPTURE) ? clock_ms < 710 :
                    scenario == SNAPSHOT_RECOVER ? clock_ms < 750 : clock_ms < 770;
        if (busy) {
            assert(!physical_left && !physical_right && !motor->measured_valid);
            assert(motor->left_count == 1380 && motor->right_count == 1380);
            assert(motor->speed_mm_s == 0 && motor->distance_mm == 0);
            if (clock_ms < 750) assert(!(stop_bits & ROBOT_FAULT_MOTOR));
        }
        if ((scenario == SNAPSHOT_ONCE && clock_ms == 710) ||
            (scenario == SNAPSHOT_RECOVER && clock_ms == 750)) {
            assert(motor->measured_valid && motor->speed_mm_s == 0);
            assert(!(stop_bits & ROBOT_FAULT_MOTOR));
        }
    }
#endif
    return E_OK;
}
void robot_wait_period(UW start, UW period, BOOL interruptible)
{
    (void)start;
    assert(period == ROBOT_MOTOR_PERIOD_MS && interruptible);
    clock_ms += period;
    if (scenario == CONTROL_GAP && clock_ms == 700) clock_ms += 50;
    /* Long enough for the stall scenario to reach MOTOR_ENCODER_STALL_MS. */
    if (clock_ms >= (scenario >= BYPASS_LEFT ? 8000u : 1000u + MOTOR_ENCODER_STALL_MS))
        longjmp(task_done, 1);
}
void tk_ext_tsk(void) { assert(!"Unexpected motor ownership failure"); longjmp(task_done, 1); }
#include "../../app_program/subsystem2/task_motor.c"

static void run(unsigned selected)
{
    scenario = selected;
    clock_ms = stop_bits = published_mode = 0;
    movement_calls = bypass_notices = 0;
    physical_left = physical_right = 0;
    published = (RobotMotor){0};
    sim_left = sim_right = 0;
    bypass_phase_n = 0;
    saw_pivot_left_while_blocked = bypass_flag = false;
    last_bypass_phase = 0;
    align_right0 = 0;
    done_ms = 0;
    moved_while_off_line = handover_steered = handover_checked = false;
    if (setjmp(task_done) == 0) motor_task(0, NULL);
    assert(bypass_notices == (ROBOT_ENCODER_FEEDBACK_ENABLE ? 0u : 1u));
}
int main(void)
{
#if APP_TEST
    run(INVALID_ENCODER);
    assert(movement_calls == 0 && !physical_left && !physical_right);
    assert(published_mode == ROBOT_DISARMED && !published.measured_valid);
    puts("Motor task TEST=1 remains disarmed despite encoder bypass setting.");
#else
    const unsigned encoder_cases[] = {INVALID_ENCODER, INVALID_AT_BOOT, TURN_INVALID,
                                      STALL_ENCODER, REVERSE_ENCODER};
    for (unsigned i = 0; i < sizeof(encoder_cases) / sizeof(encoder_cases[0]); ++i) {
        run(encoder_cases[i]);
        if (encoder_cases[i] != INVALID_AT_BOOT) assert(movement_calls > 0);
#if ROBOT_ENCODER_FEEDBACK_ENABLE
        if (encoder_cases[i] == INVALID_AT_BOOT) assert(movement_calls == 0);
        assert(published_mode == ROBOT_FAULT_STOP && (stop_bits & ROBOT_FAULT_MOTOR));
        assert(!physical_left && !physical_right);
#else
        assert(published_mode == ROBOT_FOLLOWING && stop_bits == 0 && movement_calls > 0);
        assert(physical_left || physical_right);
        if (encoder_cases[i] == TURN_INVALID) assert(physical_left != physical_right);
#endif
        if (encoder_cases[i] == INVALID_ENCODER || encoder_cases[i] == INVALID_AT_BOOT ||
            encoder_cases[i] == TURN_INVALID) {
            assert(!published.measured_valid && published.left_encoder_invalid == 1);
            assert(published.distance_mm == 0 && published.speed_mm_s == 0 && published.heading_mdeg == 0);
        }
    }
#if !ROBOT_ENCODER_FEEDBACK_ENABLE
    run(BLOCKED_RANGE);
    assert(published_mode == ROBOT_OBSTACLE_HOLD && !physical_left && !physical_right);
    const unsigned sensor_faults[] = {BAD_RANGE, STALE_RANGE, BAD_LINE, STALE_LINE};
    for (unsigned i = 0; i < sizeof(sensor_faults) / sizeof(sensor_faults[0]); ++i) {
        run(sensor_faults[i]);
        assert(published_mode == ROBOT_FAULT_STOP && !physical_left && !physical_right);
    }
    run(SYSTEM_STOP);
    assert(published_mode == ROBOT_FAULT_STOP && (stop_bits & ROBOT_FAULT_SYSTEM));
    assert(!physical_left && !physical_right);
    run(CONTROL_GAP);
    assert(published_mode == ROBOT_FAULT_STOP && (stop_bits & ROBOT_FAULT_MOTOR));
    assert(!physical_left && !physical_right);
    run(DRIVER_REJECT);
    assert(published_mode == ROBOT_FAULT_STOP && (stop_bits & ROBOT_FAULT_MOTOR));
    assert(!physical_left && !physical_right);
#endif
    run(SNAPSHOT_ONCE);
    assert(published_mode == ROBOT_FOLLOWING && !stop_bits && movement_calls > 0);
    run(SNAPSHOT_RECOVER);
    assert(published_mode == ROBOT_FOLLOWING && !stop_bits && movement_calls > 0);
    run(SNAPSHOT_TIMEOUT);
#if ROBOT_ENCODER_FEEDBACK_ENABLE
    assert(published_mode == ROBOT_FAULT_STOP && (stop_bits & ROBOT_FAULT_MOTOR));
    assert(!physical_left && !physical_right);
#else
    assert(published_mode == ROBOT_FOLLOWING && !stop_bits);
#endif
    run(SNAPSHOT_THEN_CAPTURE);
#if ROBOT_ENCODER_FEEDBACK_ENABLE
    assert(published_mode == ROBOT_FAULT_STOP && (stop_bits & ROBOT_FAULT_MOTOR));
    assert(!physical_left && !physical_right);
#else
    assert(published_mode == ROBOT_FOLLOWING && !stop_bits);
#endif
#if ROBOT_BYPASS_ENABLE
    /* Scan said LEFT: pivot left even while the bottle reads BLOCKED, run
     * every phase in order, find the line, then resume line following. */
    run(BYPASS_LEFT);
    {
        const unsigned expected[] = {BP_PIVOT_OUT, BP_LEG_OUT, BP_PIVOT_PASS, BP_LEG_PASS,
                                     BP_PIVOT_IN, BP_LEG_IN, BP_CROSS, BP_ALIGN, BP_DONE};
        if (bypass_phase_n != 9) printf("bypass phases seen: %u\n", bypass_phase_n);
        assert(bypass_phase_n == 9);
        for (unsigned i = 0; i < 9; ++i) assert(bypass_phases[i] == expected[i]);
    }
    assert(saw_pivot_left_while_blocked && !bypass_flag && !stop_bits);
    assert(published_mode == ROBOT_FOLLOWING);
    assert(handover_steered);   /* steered onto the tape at once, no straight pause */
    puts("Motor task obstacle bypass passed (LEFT, all phases, line reacquired, following resumed).");
    /* Aborted beside the line, path then clears: must NOT follow blind
     * (both white looks "centred"); resume only once the tape is seen. */
    run(BYPASS_OFF_LINE);
    {
        bool aborted = false, off = false, back = false;
        for (unsigned i = 0; i < bypass_phase_n; ++i) {
            aborted |= bypass_phases[i] == BP_ABORT;
            off |= bypass_phases[i] == BP_REPORT_OFF_LINE;
            back |= bypass_phases[i] == BP_REPORT_LINE_BACK;
        }
        assert(aborted && off && back);
    }
    assert(!moved_while_off_line && !bypass_flag && !stop_bits);
    assert(published_mode == ROBOT_FOLLOWING && (physical_left || physical_right));
    puts("Motor task bypass abort passed (held off the line, resumed on tape).");
#endif
    printf("Motor task encoder feedback=%u passed (fault policy, steering, stops, odometry validity).\n",
           (unsigned)ROBOT_ENCODER_FEEDBACK_ENABLE);
#endif
    return 0;
}
