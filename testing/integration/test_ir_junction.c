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
    s.line.state = robot_line_classify_mask(raw, white, black, &s.line.error, &s.line.black_mask);
    if (ir) {
        s.line.junction_recent = ir_junction_sample(ir, now, s.line.black_mask, true);
        s.line.edge_mask = ir->edge_mask;
        s.line.edge_ms = ir->edge_ms;
    }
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
    /* Alternating edges do not make a crossbar, even inside the former
     * 60 ms window. A single both-black glitch cannot bypass confirmation. */
    RobotSnapshot s = sample(&ir, 1002, 320, 0, false);
    assert(!s.line.junction_recent);
    s = sample(&ir, 1044, 0, 320, false);
    assert(s.line.state == ROBOT_LINE_FOUND && !s.line.junction_recent);
    assert(robot_control_with_wheels(&c, &s, 1044, true, &w).mode == ROBOT_FOLLOWING);
    s = sample(&ir, 1046, 320, 320, false);
    assert(!s.line.junction_recent && s.line.state == ROBOT_LINE_AMBIGUOUS);
    for (unsigned i = 0; i < 2; ++i) { /* repeated motor snapshots aren't extra ADC samples */
        d = robot_control_with_wheels(&c, &s, 1046 + i, true, &w);
        assert(!d.left_duty && !d.right_duty && c.route.status.stage == ROUTE_IDLE);
    }
    assert(!sample(&ir, 1048, 0, 0, false).line.junction_recent);
    assert(!sample(&ir, 1050, 320, 320, false).line.junction_recent);
    assert(sample(&ir, 1052, 320, 320, false).line.junction_recent);
    s = sample(&ir, 1074, 0, 0, false); /* confirmed marker cleared before motor tick */
    assert(s.line.state == ROBOT_LINE_FOUND && s.line.junction_recent);
    d = robot_control_with_wheels(&c, &s, 1074, true, &w);
    assert(d.mode == ROBOT_JUNCTION && c.route.status.stage == ROUTE_ENTER);

    ir = (IrJunction){0};
    assert(!ir_junction_sample(&ir, UINT32_MAX, 3, true));
    assert(ir_junction_sample(&ir, 1, 3, true));
    assert(!ir_junction_sample(&ir, 1 + ROBOT_IR_JUNCTION_HOLD_MS, 0, true));
    assert(!ir_junction_sample(&ir, 50, 3, true));
    assert(!ir_junction_sample(&ir, 52, 0, false));
    assert(!ir_junction_sample(&ir, 54, 3, true));
    assert(!ir_junction_sample(&ir, 54 + ROBOT_MOTOR_PERIOD_MS + 1, 3, true));
}

static void test_first_black_grace(void)
{
    const uint32_t start = UINT32_MAX - ROBOT_IR_JUNCTION_OBSERVE_MS - 10;
    const uint32_t hit = start + ROBOT_IR_JUNCTION_OBSERVE_MS + 2;
    RobotWheels w = {.valid = true};
    for (unsigned side = 0; side < 2; ++side) {
        RobotControl c = {.started = true};
        tick(&c, &w, start, side ? 0 : 180, side ? 180 : 0, false); /* weak graze */
        RobotDecision d = tick(&c, &w, hit, side ? 0 : 700, side ? 700 : 0, false);
        assert(d.mode == ROBOT_FOLLOWING && d.left_duty == ROBOT_BASE_DUTY && d.right_duty == d.left_duty);
        RobotControl bend = c;
        d = tick(&bend, &w, hit + ROBOT_IR_FIRST_BLACK_GRACE_MS - 1, side ? 700 : 0, side ? 0 : 700, false);
        assert(d.left_duty == d.right_duty);
        d = tick(&bend, &w, hit + ROBOT_IR_FIRST_BLACK_GRACE_MS, side ? 700 : 0, side ? 0 : 700, false);
        assert(d.left_duty != d.right_duty && bend.route.status.stage == ROUTE_IDLE);

        IrJunction ir = {0};
        sample(&ir, hit + 2, 700, 700, false);
        RobotSnapshot s = sample(&ir, hit + 4, 700, 700, false);
        d = robot_control_with_wheels(&c, &s, hit + 4, true, &w);
        assert(d.mode == ROBOT_JUNCTION && c.route.status.stage == ROUTE_ENTER);
    }
}

int main(void)
{
    test_ir_capture();
    test_first_black_grace();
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
    /* A confirmed weak crossbar still commits during the observation window. */
    IrJunction detector = {0};
    sample(&detector, 1018, ROBOT_IR_JUNCTION_LEVEL, ROBOT_IR_JUNCTION_LEVEL, false);
    RobotSnapshot confirmed = sample(&detector, 1020, ROBOT_IR_JUNCTION_LEVEL, ROBOT_IR_JUNCTION_LEVEL, false);
    d = robot_control_with_wheels(&c, &confirmed, 1020, true, &w);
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
        d = tick(&c, &w, now += 100, 1000, 0, false); /* ignore the 90-degree branch */
        assert(c.route.status.stage == ROUTE_TURN && d.left_duty < 0 && d.right_duty > 0);
    }
    int32_t angle = APP_IR_JUNCTION == ROUTE_AROUND ? 180000 : 90000;
    w.left = left_start + dir * encoder_turn_target_counts(angle, LEFT_ENCODER_COUNTS_PER_REV);
    w.right = right_start - dir * encoder_turn_target_counts(angle, RIGHT_ENCODER_COUNTS_PER_REV);
    d = tick(&c, &w, now += 100, 0, 0, false);
    IrJunction sweep = {0};
    if (APP_IR_JUNCTION == ROUTE_LEFT || APP_IR_JUNCTION == ROUTE_AROUND) {
        /* Nominal 90/180 degrees over blank floor is NOT a completed IR turn. */
        int sweep_duty = APP_IR_JUNCTION == ROUTE_AROUND ? ROBOT_UTURN_ALIGN_DUTY : ROBOT_BRANCH_ALIGN_DUTY;
        assert(c.route.status.stage == ROUTE_ALIGN_UTURN && d.left_duty == -sweep_duty);
        /* One flash from BEFORE the sweep is not evidence. Then a fresh
         * edge that clears between motor ticks must still be recognised. */
        sample(&sweep, now - 2, 0, 800, false);
        RobotSnapshot s = sample(&sweep, now += 2, 0, 0, false);
        d = robot_control_with_wheels(&c, &s, now, true, &w);
        assert(d.right_duty == sweep_duty);
        sample(&sweep, now + 2, 800, 0, false); /* near (left) sensor, then the central gap */
        s = sample(&sweep, now += 10, 165, 0, false);
        d = robot_control_with_wheels(&c, &s, now, true, &w);
        if (APP_IR_JUNCTION == ROUTE_LEFT) {
            assert(c.route.status.stage == ROUTE_OVERSHOOT_UTURN && d.left_duty == -ROBOT_LEFT_OVERSHOOT_DUTY);
            w.left -= encoder_turn_target_counts(ROBOT_LEFT_OVERSHOOT_MDEG, LEFT_ENCODER_COUNTS_PER_REV);
            w.right += encoder_turn_target_counts(ROBOT_LEFT_OVERSHOOT_MDEG, RIGHT_ENCODER_COUNTS_PER_REV);
            d = tick(&c, &w, now += 10, 0, 0, false);
        }
    } else { /* Right turn cuts pivot power even if GP27 and GP26 flashed between ticks. */
        assert(c.route.status.stage == ROUTE_ALIGN_UTURN && d.left_duty == ROBOT_BRANCH_ALIGN_DUTY);
        sample(&sweep, now - 2, 900, 0, false);
        RobotSnapshot s = sample(&sweep, now += 2, 0, 0, false);
        assert(robot_control_with_wheels(&c, &s, now, true, &w).left_duty == ROBOT_BRANCH_ALIGN_DUTY);
        sample(&sweep, now + 2, 0, 900, false);
        sample(&sweep, now + 4, 900, 0, false);
        s = sample(&sweep, now += 10, 0, 0, false);
        d = robot_control_with_wheels(&c, &s, now, true, &w);
    }
    assert(!d.left_duty && !d.right_duty && c.route.status.stage == ROUTE_SETTLE_EXIT);
    RobotSnapshot settled = sample(&sweep, now += ROBOT_ROUTE_SETTLE_MS, 0, 0, false);
    d = robot_control_with_wheels(&c, &settled, now, true, &w);
    assert(d.mode == ROBOT_JUNCTION_DONE && !d.left_duty && !d.right_duty);
    d = tick(&c, &w, now + 10, 1000, 1000, false);
    assert(d.mode == ROBOT_JUNCTION_DONE && !d.left_duty && !d.right_duty);
    puts("One-shot IR junction test passed (immediate detection, pivot, hold, obstacle stop).");
}
