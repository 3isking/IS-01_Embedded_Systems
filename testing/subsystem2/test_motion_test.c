#include <assert.h>
#include <stdio.h>
#include "../../app_program/subsystem2/motion_test.h"
static RobotDecision step(MotionTest *t, unsigned now, int l, int r,
                          bool valid, bool clear, bool stop, bool press, bool enabled)
{
    return motion_test_step(t, now, l, r, valid, clear, stop, press, enabled);
}
static void zero(RobotDecision d) { assert(!d.left_duty && !d.right_duty); }
static MotionTest start(void)
{
    MotionTest t = {0};
    zero(step(&t, 0, 0, 0, true, true, false, false, true));
    zero(step(&t, 50, 0, 0, true, true, false, false, true));
    zero(step(&t, 100, 0, 0, true, true, false, true, true));
    zero(step(&t, 150, 0, 0, true, true, false, true, true));
    assert(t.phase == MT_FORWARD);
    return t;
}
int main(void)
{
    assert(motion_forward_target(0) == 1465 && motion_forward_target(1) == 1465);
    assert(motion_turn_target(0) == 1151 && motion_turn_target(1) == 1151);
    MotionTest held = {0}; /* Boot with button held cannot arm. */
    for (unsigned now = 0; now < 1000; now += 10)
        zero(step(&held, now, 0, 0, true, true, false, true, true));
    assert(held.phase == MT_WAIT);
    MotionTest t = start();
    RobotDecision d = step(&t, 160, 0, 0, true, true, false, false, true);
    assert(d.left_duty == MT_DUTY && d.right_duty == MT_DUTY);
    d = step(&t, 170, 1465, 1400, true, true, false, false, true);
    assert(d.left_duty == 0 && d.right_duty == MT_DUTY);
    zero(step(&t, 180, 1465, 1465, true, true, false, false, true));
    assert(t.phase == MT_SETTLE);
    zero(step(&t, 1179, 1470, 1471, true, true, false, false, true));
    assert(t.phase == MT_SETTLE);
    zero(step(&t, 1180, 1470, 1471, true, true, false, false, true));
    assert(t.phase == MT_TURN_LEFT);
    assert(t.origin[0] == 1470 && t.origin[1] == 1471); /* coast included */
    d = step(&t, 1190, 1470, 1471, true, true, false, false, true);
    assert(d.left_duty == -MT_DUTY && d.right_duty == MT_DUTY);
    zero(step(&t, 1200, 319, 2622, true, true, false, false, true));
    assert(t.phase == MT_FINAL_SETTLE);
    zero(step(&t, 2200, 319, 2622, true, true, false, false, true));
    assert(t.phase == MT_DONE);
    zero(step(&t, 3000, 319, 2622, true, true, false, true, true));
    assert(t.phase == MT_DONE); /* no automatic repeat */
    for (unsigned fault = 0; fault < 5; ++fault) {
        t = start();
        d = step(&t, 160, fault == 4 ? -MOTOR_ENCODER_WRONG_DIRECTION_COUNTS - 1 : 0, 0,
                 fault != 0, fault != 1, fault == 2, false, fault != 3);
        zero(d); assert(t.phase == MT_ABORT);
    }
    t = start();
    zero(step(&t, 150 + MT_STALL_MS, 0, 0, true, true, false, false, true));
    assert(t.phase == MT_ABORT && t.reason == MT_STALL);
    t = start();
    zero(step(&t, 8150, 200, 200, true, true, false, false, true));
    assert(t.phase == MT_ABORT && t.reason == MT_TIMEOUT);
    /* Both wheels are monitored, not just average travel. */
    t = start();
    zero(step(&t, 150 + MT_STALL_MS, 1465, 0, true, true, false, false, true));
    assert(t.reason == MT_STALL);
    puts("Powered-test policy passed (button, targets, settling, turn, one-shot, faults, stalls, timeout).");
    return 0;
}
