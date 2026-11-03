#include "motion_test.h"
#include "encoder_odometry.h"

uint32_t motion_forward_target(unsigned wheel)
{
    uint32_t cpr = wheel ? RIGHT_ENCODER_COUNTS_PER_REV : LEFT_ENCODER_COUNTS_PER_REV;
    return (uint32_t)encoder_distance_target_counts(MOTOR_TEST_FORWARD_MM, cpr);
}
uint32_t motion_turn_target(unsigned wheel)
{
    uint32_t cpr = wheel ? RIGHT_ENCODER_COUNTS_PER_REV : LEFT_ENCODER_COUNTS_PER_REV;
    return (uint32_t)encoder_turn_target_counts(MOTOR_TEST_TURN_MDEG, cpr);
}
static RobotDecision zero(const MotionTest *t)
{
    return (RobotDecision){0, 0, t->phase == MT_ABORT ? ROBOT_FAULT_STOP : ROBOT_DISARMED,
                           t->phase == MT_ABORT ? ROBOT_FAULT_MOTOR : 0};
}
static RobotDecision abort_test(MotionTest *t, unsigned reason)
{
    t->phase = MT_ABORT; t->reason = reason;
    return zero(t);
}
static void begin_phase(MotionTest *t, unsigned phase, uint32_t now,
                        int32_t left, int32_t right)
{
    t->phase = phase; t->phase_since = now;
    t->origin[0] = left; t->origin[1] = right;
    for (unsigned i = 0; i < 2; ++i) {
        t->last_progress_ms[i] = now;
        t->last_progress[i] = t->progress[i] = 0;
    }
}
static bool button_event(MotionTest *t, bool pressed, uint32_t now)
{
    if (!t->button_initialised || t->raw_button != pressed) {
        t->button_initialised = true;
        t->raw_button = pressed; t->button_since = now;
        return false;
    }
    if (now - t->button_since < 50) return false;
    if (!pressed) t->released = true;
    bool rising = pressed && !t->stable_button;
    t->stable_button = pressed;
    return rising && t->released;
}
RobotDecision motion_test_step(MotionTest *t, uint32_t now,
                              int32_t left, int32_t right, bool encoder_valid,
                              bool range_clear, bool stop_requested,
                              bool button_pressed, bool enabled)
{
    bool press = button_event(t, button_pressed, now);
    if (t->phase == MT_ABORT || t->phase == MT_DONE) return zero(t);
    if (t->phase == MT_WAIT) {
        if (enabled && encoder_valid && range_clear && !stop_requested && press)
            begin_phase(t, MT_FORWARD, now, left, right);
        return zero(t); /* capture origin; motion begins next control cycle */
    }
    if (press) return abort_test(t, MT_STOP_REQUEST); /* second button press aborts */
    if (!enabled) return abort_test(t, MT_DISABLED);
    if (!encoder_valid) return abort_test(t, MT_FEEDBACK);
    if (stop_requested) return abort_test(t, MT_STOP_REQUEST);
    if (!range_clear) return abort_test(t, MT_RANGE);
    if (t->phase == MT_SETTLE || t->phase == MT_FINAL_SETTLE) {
        if (now - t->phase_since >= MT_SETTLE_MS) {
            if (t->phase == MT_SETTLE) begin_phase(t, MT_TURN_LEFT, now, left, right);
            else t->phase = MT_DONE;
        }
        return zero(t);
    }
    if (now - t->phase_since >= MT_TIMEOUT_MS) return abort_test(t, MT_TIMEOUT);
    int32_t current[2] = {left, right};
    int duty[2] = {0};
    bool complete = true;
    for (unsigned i = 0; i < 2; ++i) {
        int direction = t->phase == MT_TURN_LEFT && i == 0 ? -1 : 1;
        int32_t delta = (int32_t)((uint32_t)current[i] - (uint32_t)t->origin[i]);
        int64_t progress = (int64_t)delta * direction;
        if (progress < -MOTOR_ENCODER_WRONG_DIRECTION_COUNTS || progress > INT32_MAX) return abort_test(t, MT_WRONG_DIRECTION);
        t->progress[i] = (int32_t)progress;
        uint32_t target = t->phase == MT_FORWARD ? motion_forward_target(i) : motion_turn_target(i);
        if (progress >= target) continue; /* stop each wheel independently */
        complete = false;
        if (progress >= (int64_t)t->last_progress[i] + MOTOR_ENCODER_PROGRESS_COUNTS) {
            t->last_progress[i] = (int32_t)progress;
            t->last_progress_ms[i] = now;
        }
        if (now - t->last_progress_ms[i] >= MT_STALL_MS) return abort_test(t, MT_STALL);
        duty[i] = direction * MT_DUTY;
    }
    if (complete) {
        t->phase = t->phase == MT_FORWARD ? MT_SETTLE : MT_FINAL_SETTLE;
        t->phase_since = now;
        return zero(t);
    }
    return (RobotDecision){duty[0], duty[1], ROBOT_FOLLOWING, 0};
}
