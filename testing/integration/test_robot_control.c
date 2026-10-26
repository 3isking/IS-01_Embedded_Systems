// Host tests for integrated motion policy: bash tools/test_robot.sh
#include <assert.h>
#include <stdio.h>
#include "robot_config.h"
#include "robot_model.h"

static RobotSnapshot healthy(uint32_t now)
{
    RobotSnapshot s = {0};
    s.line = (RobotLine){now, {0}, 0, ROBOT_LINE_FOUND};
    s.range = (RobotRange){now, 100, ROBOT_RANGE_CLEAR, 0};
    return s;
}

static RobotDecision step(RobotControl *c, RobotSnapshot *s, uint32_t now)
{
    s->line.timestamp_ms = s->range.timestamp_ms = now;
    return robot_control_step(c, s, now, true);
}

static RobotControl started(void)
{
    RobotControl c = {0};
    RobotSnapshot s = healthy(0);
    for (uint32_t t = 0; t <= ROBOT_START_DWELL_MS; t += 10) step(&c, &s, t);
    assert(c.started);
    return c;
}

int main(void)
{
    RobotControl c = {0};
    RobotSnapshot s = healthy(0);
    RobotDecision d = robot_control_step(&c, &s, 0, false);
    assert(d.left_duty == 0 && d.right_duty == 0 && d.mode == ROBOT_DISARMED);

    /* Startup requires a continuous healthy dwell, and never launches blocked. */
    c = (RobotControl){0};
    s.range.state = ROBOT_RANGE_BLOCKED;
    for (uint32_t t = 0; t < 5000; t += 10) assert(step(&c, &s, t).left_duty == 0);
    assert(!c.started && !c.latched);
    s = healthy(0);
    for (uint32_t t = 0; t < ROBOT_START_DWELL_MS; t += 10) assert(step(&c, &s, t).left_duty == 0);
    s.line.state = ROBOT_LINE_LOST;
    step(&c, &s, ROBOT_START_DWELL_MS);
    s.line.state = ROBOT_LINE_FOUND;
    assert(step(&c, &s, ROBOT_START_DWELL_MS + 10).left_duty == 0);
    assert(!c.started);

    c = started();
    s = healthy(3000);
    d = step(&c, &s, 3000);
    assert(d.mode == ROBOT_FOLLOWING && d.left_duty == ROBOT_BASE_DUTY);
    s.line.error = 1000;
    d = step(&c, &s, 3010);
    assert(d.left_duty > d.right_duty);
    s.line.error = -5000; /* clamped */
    d = step(&c, &s, 3020);
    assert(d.right_duty == ROBOT_BASE_DUTY + ROBOT_STEER_DUTY);

    /* Obstacle latches until reset, even after the path clears. */
    s = healthy(3030);
    s.range.state = ROBOT_RANGE_BLOCKED;
    d = step(&c, &s, 3030);
    assert(d.left_duty == 0 && d.mode == ROBOT_OBSTACLE_HOLD);
    s.range.state = ROBOT_RANGE_CLEAR;
    d = step(&c, &s, 4000);
    assert(d.left_duty == 0 && d.mode == ROBOT_OBSTACLE_HOLD);
    s.stop_latched = ROBOT_FAULT_LINE; /* another cause becomes a fault stop */
    assert(step(&c, &s, 4010).mode == ROBOT_FAULT_STOP);

    /* Short line loss outputs zero; 300 ms latches. */
    c = started();
    s = healthy(3000);
    s.line.state = ROBOT_LINE_LOST;
    d = step(&c, &s, 3000);
    assert(d.left_duty == 0 && d.mode == ROBOT_LINE_WAIT && !c.latched);
    s.line.state = ROBOT_LINE_FOUND;
    assert(step(&c, &s, 3100).left_duty > 0);
    s.line.state = ROBOT_LINE_LOST;
    step(&c, &s, 3200);
    assert(!c.latched);
    d = step(&c, &s, 3200 + ROBOT_LINE_LOSS_MS);
    assert(c.latched & ROBOT_FAULT_LINE);

    /* Stale data, ambiguous junction, invalid range, external stop, motor fault. */
    c = started();
    s = healthy(3000);
    d = robot_control_step(&c, &s, 3000 + ROBOT_LINE_MAX_AGE_MS + 1, true);
    assert(d.left_duty == 0 && (c.latched & ROBOT_FAULT_LINE));
    c = started();
    s = healthy(3000);
    s.line.state = ROBOT_LINE_AMBIGUOUS;
    assert(step(&c, &s, 3000).left_duty == 0 && (c.latched & ROBOT_FAULT_LINE));
    c = started();
    s = healthy(3000);
    s.range.distance_cm = 0;
    assert(step(&c, &s, 3000).left_duty == 0 && (c.latched & ROBOT_FAULT_RANGE));
    c = started();
    s = healthy(3000);
    s.range.distance_cm = 511; /* echo beyond range is clear, not missing */
    assert(step(&c, &s, 3000).left_duty > 0);
    s.stop_latched = ROBOT_FAULT_SYSTEM;
    assert(step(&c, &s, 3010).left_duty == 0);
    c = started();
    s = healthy(3000);
    s.faults = ROBOT_FAULT_MOTOR;
    assert(step(&c, &s, 3000).left_duty == 0);

    /* Noncritical: network and terrain faults alone do not stop line following. */
    c = started();
    s = healthy(3000);
    s.faults = ROBOT_FAULT_NETWORK | ROBOT_FAULT_TERRAIN;
    assert(step(&c, &s, 3000).left_duty > 0);

    /* Unsigned timestamp rollover. */
    c = (RobotControl){0};
    s = healthy(UINT32_MAX - 1000);
    for (uint32_t i = 0; i <= ROBOT_START_DWELL_MS / 10; ++i)
        step(&c, &s, UINT32_MAX - 1000 + i * 10);
    assert(c.started);

    /* Line classifier. */
    const uint16_t white[3] = {500, 500, 500}, black[3] = {3000, 3000, 3000};
    uint16_t centre[3] = {500, 3000, 500}, right[3] = {500, 1700, 3000};
    uint16_t lost[3] = {500, 500, 500}, all[3] = {3000, 3000, 3000};
    uint16_t edges[3] = {3000, 500, 3000}, bad_black[3] = {600, 3000, 3000};
    int16_t error;
    assert(robot_line_classify(centre, white, black, &error) == ROBOT_LINE_FOUND && error == 0);
    assert(robot_line_classify(right, white, black, &error) == ROBOT_LINE_FOUND && error > 0);
    assert(robot_line_classify(lost, white, black, &error) == ROBOT_LINE_LOST);
    assert(robot_line_classify(all, white, black, &error) == ROBOT_LINE_AMBIGUOUS);
    assert(robot_line_classify(edges, white, black, &error) == ROBOT_LINE_AMBIGUOUS);
    assert(robot_line_classify(centre, white, bad_black, &error) == ROBOT_LINE_FAULT);
    uint16_t inverted_white[3] = {3000, 3000, 3000}, inverted_black[3] = {500, 500, 500};
    uint16_t inverted_centre[3] = {3000, 500, 3000};
    assert(robot_line_classify(inverted_centre, inverted_white, inverted_black, &error)
           == ROBOT_LINE_FOUND && error == 0);
    puts("All robot integration policy tests passed.");
}
