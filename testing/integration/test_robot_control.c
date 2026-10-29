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
    s.line.error = 1000 * ROBOT_STEER_DIRECTION;
    d = step(&c, &s, 3010);
    assert(d.left_duty > d.right_duty && d.right_duty == ROBOT_SHARP_INNER_DUTY);
    int8_t first_outer = d.left_duty;
    d = step(&c, &s, 3020); /* sustained bend boosts outer wheel further */
    assert(d.left_duty > first_outer && d.right_duty == ROBOT_SHARP_INNER_DUTY);
    s.line.error = -5000 * ROBOT_STEER_DIRECTION; /* clamped steep turn other way */
    d = step(&c, &s, 3030);
    assert(d.right_duty >= ROBOT_SHARP_OUTER_DUTY && d.left_duty == ROBOT_SHARP_INNER_DUTY);

    /* Obstacle holds at zero duty (including during a multi-second servo scan)
     * and resumes automatically once a fresh CLEAR reading arrives. */
    s = healthy(3030);
    s.range.state = ROBOT_RANGE_BLOCKED;
    d = step(&c, &s, 3030);
    assert(d.left_duty == 0 && d.right_duty == 0 && d.mode == ROBOT_OBSTACLE_HOLD && !c.latched);
    s.line.timestamp_ms = 5530; /* range stays at 3030 during servo sweep */
    d = robot_control_step(&c, &s, 5530, true);
    assert(d.left_duty == 0 && d.right_duty == 0 && d.mode == ROBOT_OBSTACLE_HOLD && !c.latched);
    RobotControl stale_clear = c;
    s.range.state = ROBOT_RANGE_CLEAR;
    d = robot_control_step(&stale_clear, &s, 5540, true); /* stale CLEAR faults */
    assert(d.left_duty == 0 && d.mode == ROBOT_FAULT_STOP && (stale_clear.latched & ROBOT_FAULT_RANGE));
    d = step(&c, &s, 5540); /* fresh CLEAR resumes FOLLOWING */
    assert(d.left_duty == ROBOT_BASE_DUTY && d.right_duty == ROBOT_BASE_DUTY && d.mode == ROBOT_FOLLOWING);
    s.stop_latched = ROBOT_FAULT_LINE; /* latched fault stops permanently */
    assert(step(&c, &s, 5550).mode == ROBOT_FAULT_STOP);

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

    /* Stale data, head-on/curved both-black handling, invalid range, external stop, motor fault. */
    c = started();
    s = healthy(3000);
    d = robot_control_step(&c, &s, 3000 + ROBOT_LINE_MAX_AGE_MS + 1, true);
    assert(d.left_duty == 0 && (c.latched & ROBOT_FAULT_LINE));
    c = started();
    s = healthy(3000);
    s.line.state = ROBOT_LINE_AMBIGUOUS; /* head-on both-black pauses without latching */
    d = step(&c, &s, 3000);
    assert(d.left_duty == 0 && d.right_duty == 0 && d.mode == ROBOT_LINE_WAIT && !c.latched);
    s.line.state = ROBOT_LINE_FOUND;
    s.line.error = -1000; /* left sensor enters curve first */
    d = step(&c, &s, 3500);
    assert(d.mode == ROBOT_FOLLOWING &&
           (ROBOT_STEER_DIRECTION > 0 ? d.left_duty < d.right_duty : d.left_duty > d.right_duty));
    s.line.state = ROBOT_LINE_AMBIGUOUS; /* thick curve covers both sensors mid-turn */
    d = step(&c, &s, 3510);
    assert(d.mode == ROBOT_FOLLOWING && d.left_duty >= 0 && d.right_duty >= 0 &&
           (ROBOT_STEER_DIRECTION > 0 ? d.left_duty < d.right_duty : d.left_duty > d.right_duty) &&
           !c.latched);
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

    /* GP26/GP27 straddle the line. GP28 must never affect steering. */
    const uint16_t white[3] = {500, 500, 500}, black[3] = {3000, 3000, 3000};
    int16_t error;
    for (unsigned barcode = 0; barcode < 3; ++barcode) {
        uint16_t raw[3] = {500, 500, barcode == 0 ? 500 : barcode == 1 ? 3000 : 65535};
        for (unsigned pattern = 0; pattern < 4; ++pattern) {
            raw[0] = (pattern & 1) ? 3000 : 500;
            raw[1] = (pattern & 2) ? 3000 : 500;
            uint8_t state = robot_line_classify(raw, white, black, &error);
            assert(state == (pattern == 3 ? ROBOT_LINE_AMBIGUOUS : ROBOT_LINE_FOUND));
            assert(error == (pattern == 1 ? -1000 : pattern == 2 ? 1000 : 0));
            c = started();
            s = healthy(3000);
            s.line.state = state;
            s.line.error = error;
            d = step(&c, &s, 3000);
            if (pattern == 0)
                assert(d.left_duty == ROBOT_BASE_DUTY && d.right_duty == ROBOT_BASE_DUTY);
            else if (pattern == 1)
                assert(d.left_duty >= 0 && d.right_duty >= 0 &&
                       (ROBOT_STEER_DIRECTION > 0 ? d.left_duty < d.right_duty : d.left_duty > d.right_duty));
            else if (pattern == 2)
                assert(d.left_duty >= 0 && d.right_duty >= 0 &&
                       (ROBOT_STEER_DIRECTION > 0 ? d.left_duty > d.right_duty : d.left_duty < d.right_duty));
            else assert(d.left_duty == 0 && d.right_duty == 0);
        }
    }
    /* Barcode calibration may have no contrast, or even invalid ADC values. */
    uint16_t barcode_white[3] = {500, 500, 65535}, barcode_black[3] = {3000, 3000, 65535};
    uint16_t straight[3] = {500, 500, 65535};
    assert(robot_line_classify(straight, barcode_white, barcode_black, &error)
           == ROBOT_LINE_FOUND && error == 0);
    /* Each steering sensor still rejects zero contrast and invalid ADC codes. */
    for (unsigned i = 0; i < 2; ++i) {
        uint16_t bad_black[3] = {3000, 3000, 3000}, bad_raw[3] = {500, 500, 500};
        bad_black[i] = 500;
        assert(robot_line_classify(straight, white, bad_black, &error) == ROBOT_LINE_FAULT);
        bad_raw[i] = 4096;
        assert(robot_line_classify(bad_raw, white, black, &error) == ROBOT_LINE_FAULT);
        bad_black[i] = 600;
        assert(robot_line_classify(straight, white, bad_black, &error) ==
               (ROBOT_MIN_IR_CONTRAST <= 100 ? ROBOT_LINE_FOUND : ROBOT_LINE_FAULT));
    }
    /* 15% white deadband -> straight; partial edge -> proportional forward arc;
     * >=60% on both steering sensors -> ambiguous stop. */
    uint16_t deadband[3] = {874, 500, 0}; /* 374/2500 = 14.9% */
    assert(robot_line_classify(deadband, white, black, &error) == ROBOT_LINE_FOUND && error == 0);
    uint16_t graze_left[3] = {1750, 500, 0}; /* 50% contrast -> -500 */
    assert(robot_line_classify(graze_left, white, black, &error) == ROBOT_LINE_FOUND && error == -500);
    c = started();
    s = healthy(3000);
    s.line.state = ROBOT_LINE_FOUND;
    s.line.error = error;
    d = step(&c, &s, 3000);
    assert(d.left_duty > 0 && d.right_duty > 0 &&
           (ROBOT_STEER_DIRECTION > 0
                ? (d.left_duty < ROBOT_BASE_DUTY && d.right_duty > ROBOT_BASE_DUTY)
                : (d.left_duty > ROBOT_BASE_DUTY && d.right_duty < ROBOT_BASE_DUTY)));
    uint16_t both_black_edge[3] = {2000, 2000, 0}; /* 60% on both -> stop */
    assert(robot_line_classify(both_black_edge, white, black, &error) == ROBOT_LINE_AMBIGUOUS);
    uint16_t inverted_white[3] = {3000, 3000, 0}, inverted_black[3] = {500, 500, 0};
    uint16_t inverted_left[3] = {500, 3000, 0};
    assert(robot_line_classify(inverted_left, inverted_white, inverted_black, &error)
           == ROBOT_LINE_FOUND && error == -1000);
    /* Both-white observations can complete the startup dwell. */
    c = (RobotControl){0};
    s = healthy(0);
    s.line.state = robot_line_classify(straight, white, black, &s.line.error);
    for (uint32_t t = 0; t <= ROBOT_START_DWELL_MS; t += 10) d = step(&c, &s, t);
    assert(c.started && d.left_duty == ROBOT_BASE_DUTY && d.right_duty == ROBOT_BASE_DUTY);
    puts("All robot integration policy tests passed.");
}
