#include <assert.h>
#include <stdio.h>
#include "subsystem2/junction_route.h"
#include "subsystem3/ir_junction.h"

static RobotSnapshot sample(IrJunction *ir, uint32_t now, unsigned left, unsigned right, bool blocked)
{
    const uint16_t white[3] = {200, 200, 0}, black[3] = {3200, 3200, 0};
    const uint16_t raw[3] = {200 + 3 * left, 200 + 3 * right, 4095};
    RobotSnapshot s = {.line = {.timestamp_ms = now, .barcode_char = 'U', .barcode_seq = 1},
        .range = {now, 100, blocked ? ROBOT_RANGE_BLOCKED : ROBOT_RANGE_CLEAR, 0}};
    uint8_t mask;
    s.line.state = robot_line_classify_mask(raw, white, black, &s.line.error, &mask);
    if (ir) s.line.junction_recent = ir_junction_sample(ir, now, mask, true);
    return s;
}

static RobotDecision tick(RobotControl *c, RobotWheels *w, uint32_t now,
                          unsigned left, unsigned right, bool blocked)
{
    RobotSnapshot s = sample(NULL, now, left, right, blocked);
    return robot_control_with_wheels(c, &s, now, true, w);
}

static void test_ir_capture(void)
{
    RobotControl c = {.started = true};
    RobotWheels w = {.valid = true};
    IrJunction ir = {0};
    RobotDecision d = tick(&c, &w, 1000, 200, 0, false);
    assert(d.left_duty == d.right_duty && c.junction_probe);
    /* A weak flash on one sensor is not a junction. Both at 32% (below the
     * old 45% threshold), even in different samples, must trigger entry. */
    RobotSnapshot s = sample(&ir, 1002, 320, 0, false);
    assert(!s.line.junction_recent);
    s = sample(&ir, 1044, 0, 320, false);
    assert(s.line.state == ROBOT_LINE_FOUND && s.line.junction_recent);
    s = sample(&ir, 1074, 0, 0, false); /* 30 ms later, marker already clear */
    assert(s.line.state == ROBOT_LINE_FOUND && s.line.junction_recent);
    d = robot_control_with_wheels(&c, &s, 1074, true, &w);
    assert(d.mode == ROBOT_JUNCTION && c.route.status.stage == ROUTE_ENTER);

    ir = (IrJunction){0};
    assert(!ir_junction_sample(&ir, UINT32_MAX - 10, 2, true));
    assert(ir_junction_sample(&ir, 5, 1, true));
    assert(!ir_junction_sample(&ir, 5 + ROBOT_IR_JUNCTION_HOLD_MS, 0, true));
    assert(!ir_junction_sample(&ir, 40, 0, false));
    assert(!ir_junction_sample(&ir, 42, 2, true));
    assert(!ir_junction_sample(&ir, 42 + ROBOT_IR_JUNCTION_SKEW_MS + 1, 1, true));
}

int main(void)
{
    test_ir_capture();
    RobotControl c = {.started = true};
    RobotWheels w = {.valid = true};
    RobotDecision d = tick(&c, &w, 1000, 1000, 0, false);
    assert(d.mode == ROBOT_FOLLOWING && d.left_duty == ROBOT_BASE_DUTY && d.right_duty == ROBOT_BASE_DUTY);
    assert(c.route.status.stage == ROUTE_IDLE && !c.crossing_pending && c.junction_probe);
    RobotControl bend = c;
    d = tick(&bend, &w, 1000 + ROBOT_IR_JUNCTION_OBSERVE_MS - 1, 0, 1000, false);
    assert(d.left_duty == d.right_duty);
    d = tick(&bend, &w, 1000 + ROBOT_IR_JUNCTION_OBSERVE_MS, 0, 1000, false);
    assert(d.left_duty != d.right_duty && bend.route.status.stage == ROUTE_IDLE);
    d = tick(&c, &w, 1010, 1000, 0, true);
    assert(d.mode == ROBOT_OBSTACLE_HOLD && !d.left_duty && !d.right_duty);
    assert(c.route.status.stage == ROUTE_IDLE);
    /* The next sample clears the obstacle and both sensors see the marker.
     * Even partially dark sensors commit before the observation window ends. */
    d = tick(&c, &w, 1020, ROBOT_IR_JUNCTION_LEVEL, ROBOT_IR_JUNCTION_LEVEL, false);
    assert(d.mode == ROBOT_JUNCTION && d.left_duty > 0 && d.right_duty > 0);
    assert(c.route.status.stage == ROUTE_ENTER && c.route.status.action == APP_IR_JUNCTION);
    RobotControl interrupted = c;
    d = tick(&interrupted, &w, 1030, 1000, 1000, true);
    assert(d.mode == ROBOT_OBSTACLE_HOLD && !d.left_duty && !d.right_duty);
    d = tick(&interrupted, &w, 1040, 0, 0, false);
    assert(d.mode == ROBOT_LINE_WAIT && interrupted.route.status.stage == ROUTE_ABORTED);

    w.left = encoder_distance_target_counts(ROBOT_ROUTE_ENTRY_MM, LEFT_ENCODER_COUNTS_PER_REV);
    w.right = encoder_distance_target_counts(ROBOT_ROUTE_ENTRY_MM, RIGHT_ENCODER_COUNTS_PER_REV);
    d = tick(&c, &w, 1100, 0, 0, false);
    assert(!d.left_duty && !d.right_duty && c.route.status.stage == ROUTE_SETTLE_TURN);
    uint32_t now = 1100 + ROBOT_ROUTE_SETTLE_MS;
    d = tick(&c, &w, now, 0, 0, false);
    int dir = APP_IR_JUNCTION == ROUTE_RIGHT ? 1 : -1;
    assert(d.left_duty == dir * ROBOT_ROUTE_TURN_DUTY && d.right_duty == -d.left_duty);
    int32_t left_start = w.left, right_start = w.right;
    if (APP_IR_JUNCTION == ROUTE_AROUND) {
        w.left = left_start + dir * encoder_turn_target_counts(90000, LEFT_ENCODER_COUNTS_PER_REV);
        w.right = right_start - dir * encoder_turn_target_counts(90000, RIGHT_ENCODER_COUNTS_PER_REV);
        d = tick(&c, &w, now += 100, 0, 0, false);
        assert(c.route.status.stage == ROUTE_TURN && d.left_duty < 0 && d.right_duty > 0);
    }
    int32_t angle = APP_IR_JUNCTION == ROUTE_AROUND ? 180000 : 90000;
    w.left = left_start + dir * encoder_turn_target_counts(angle, LEFT_ENCODER_COUNTS_PER_REV);
    w.right = right_start - dir * encoder_turn_target_counts(angle, RIGHT_ENCODER_COUNTS_PER_REV);
    d = tick(&c, &w, now += 100, 0, 0, false);
    assert(!d.left_duty && !d.right_duty && c.route.status.stage == ROUTE_SETTLE_EXIT);
    d = tick(&c, &w, now += ROBOT_ROUTE_SETTLE_MS, 0, 0, false);
    assert(d.mode == ROBOT_JUNCTION_DONE && !d.left_duty && !d.right_duty);
    d = tick(&c, &w, now + 10, 1000, 1000, false);
    assert(d.mode == ROBOT_JUNCTION_DONE && !d.left_duty && !d.right_duty);
    puts("One-shot IR junction test passed (immediate detection, pivot, hold, obstacle stop).");
}
