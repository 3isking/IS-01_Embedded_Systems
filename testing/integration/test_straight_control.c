#include <assert.h>
#include <stdio.h>
#include "robot_model.h"
#include "robot_config.h"

static void stopped(RobotDecision d)
{
    assert(d.left_duty == 0 && d.right_duty == 0);
}

int main(void)
{
    RobotControl c = {0};
    RobotSnapshot s = {0}; /* No line sensor updates at all. */
    stopped(robot_control_step(&c, &s, 0, true));
    for (unsigned now = 10; now <= 600; now += 10) {
        s.range = (RobotRange){now, 100, ROBOT_RANGE_CLEAR, 0};
        RobotDecision d = robot_control_step(&c, &s, now, true);
        if (now < 510) stopped(d);
        else assert(d.left_duty == ROBOT_BASE_DUTY && d.right_duty == ROBOT_BASE_DUTY);
    }
    s.range = (RobotRange){610, 25, ROBOT_RANGE_BLOCKED, 0};
    RobotDecision d = robot_control_step(&c, &s, 610, true);
    stopped(d);
    assert(d.mode == ROBOT_OBSTACLE_HOLD);
    stopped(robot_control_step(&c, &s, 1000, true)); /* Stale blocked holds. */
    s.range = (RobotRange){1010, 100, ROBOT_RANGE_CLEAR, 0};
    d = robot_control_step(&c, &s, 1010, true);
    assert(d.left_duty == ROBOT_BASE_DUTY && d.right_duty == ROBOT_BASE_DUTY);
    stopped(robot_control_step(&c, &s, 1010, false));
    stopped(robot_control_step(&c, &s, 1400, true)); /* Stale clear stops. */
    assert(c.latched & ROBOT_FAULT_RANGE);
    for (unsigned now = 1410; now <= 2500; now += 10) {
        s.range = (RobotRange){now, 100, ROBOT_RANGE_CLEAR, 0};
        d = robot_control_step(&c, &s, now, true);
        if (now < 2410) stopped(d);
    }
    assert(d.left_duty == ROBOT_BASE_DUTY && d.right_duty == ROBOT_BASE_DUTY);
    s.range = (RobotRange){2510, 0, ROBOT_RANGE_FAULT, 1};
    stopped(robot_control_step(&c, &s, 2510, true));
    s.stop_latched = ROBOT_FAULT_MOTOR;
    stopped(robot_control_step(&c, &s, 2520, true));
    assert(c.latched & ROBOT_FAULT_MOTOR);
    puts("Straight-only control tests passed (no line, startup, block, clear, stale, recovery, fault, disarm).");
    return 0;
}
