#include <assert.h>
#include <stdio.h>
#include "subsystem2/junction_route.h"
#include "subsystem3/barcode_nav.h"

#define NARROW_COUNTS 36u /* per wheel, ~2.5 mm of forward travel */
typedef struct {
    BarcodeNav decoder;
    uint32_t count, time;
    unsigned detections;
    char last;
} Scan;

static void sample(Scan *s, uint16_t raw, unsigned advance)
{
    const BarcodeThresholds thresholds = barcode_thresholds_for_levels(210, 3300,
        ROBOT_ROUTE_BLACK_LEVEL, ROBOT_ROUTE_WHITE_LEVEL);
    s->time += ROBOT_LINE_PERIOD_MS * 1000u;
    s->count += advance;
    char decoded = barcode_nav_sample(&s->decoder, &thresholds, raw, s->time, true,
                                      (int32_t)s->count, (int32_t)s->count);
    if (decoded) {
        s->last = decoded;
        ++s->detections;
    }
}

static void band(Scan *s, uint16_t raw, unsigned counts)
{
    /* Real-time speed varies with each sample. Space elements in wheel distance. */
    while (counts) {
        unsigned jump = 1u + s->count % 4u;
        if (jump > counts) jump = counts;
        sample(s, raw, jump);
        counts -= jump;
    }
}

static void symbol(Scan *s, char c, bool reverse)
{
    unsigned pattern = 0;
    while (pattern < 512 && code39_pattern_character(pattern) != c) ++pattern;
    assert(pattern < 512);
    for (unsigned i = 0; i < 9; ++i) {
        bool wide = pattern & (1u << (reverse ? i : 8u - i));
        /* Narrow bars have ~50% of full-black contrast, weaker than the
         * diagnostic edge stream's threshold. Pause mid-bar without moving. */
        uint16_t raw = i % 2 ? 210 : wide ? 3300 : 1750;
        band(s, raw, NARROW_COUNTS / 2);
        for (unsigned tick = 0; tick < 40; ++tick) sample(s, raw, 0);
        band(s, raw, NARROW_COUNTS * (wide ? 3 : 1) - NARROW_COUNTS / 2);
    }
}

static void test_scan(void)
{
    Scan s = {.time = UINT32_MAX - 10000, .count = INT32_MAX - 10};
    band(&s, 210, NARROW_COUNTS * 12);
    symbol(&s, '*', false);
    band(&s, 210, NARROW_COUNTS);
    symbol(&s, 'L', false);
    band(&s, 210, NARROW_COUNTS);
    assert(s.detections == 0); /* bare character isn't a route frame */
    symbol(&s, '*', false);
    band(&s, 210, NARROW_COUNTS);
    for (unsigned tick = 0; tick < 150; ++tick) sample(&s, 210, 0);
    assert(s.detections == 0); /* a pause can't replace the trailing white margin */
    band(&s, 210, NARROW_COUNTS * 11);
    assert(s.detections == 1 && s.last == 'L');
    band(&s, 210, NARROW_COUNTS * 12);
    assert(s.detections == 1); /* no re-send from persistent sensor state */

    for (unsigned reverse = 0; reverse <= 1; ++reverse) {
        s = (Scan){0};
        band(&s, 210, NARROW_COUNTS * 12);
        symbol(&s, '*', reverse);
        band(&s, 210, NARROW_COUNTS);
        symbol(&s, 'R', reverse);
        band(&s, 210, NARROW_COUNTS);
        if (!reverse) { /* Multi-character payload, not a route command. */
            symbol(&s, 'U', false);
            band(&s, 210, NARROW_COUNTS);
        }
        symbol(&s, '*', reverse);
        band(&s, 210, NARROW_COUNTS * 12);
        assert(s.detections == 0);
    }

    s = (Scan){0};
    band(&s, 210, NARROW_COUNTS * 12);
    symbol(&s, '*', false);
    band(&s, 210, NARROW_COUNTS);
    s.time += 30000; /* acquisition gap invalidates the partial scan */
    symbol(&s, 'F', false);
    band(&s, 210, NARROW_COUNTS);
    symbol(&s, '*', false);
    band(&s, 210, NARROW_COUNTS * 12);
    assert(s.detections == 0);
}

static RobotSnapshot track(void)
{
    return (RobotSnapshot){.line = {.state = ROBOT_LINE_FOUND},
                           .range = {.state = ROBOT_RANGE_CLEAR, .distance_cm = 100}};
}

static RobotDecision step(RobotControl *c, RobotSnapshot *s, RobotWheels *w, uint32_t t)
{
    s->line.timestamp_ms = s->range.timestamp_ms = t;
    return robot_control_with_wheels(c, s, t, true, w);
}

static void both_stopped(RobotDecision d, uint8_t mode)
{
    assert(!d.left_duty && !d.right_duty && d.mode == mode);
}

static void junction(RobotControl *c, RobotSnapshot *s, RobotWheels *w, uint32_t t, uint8_t action)
{
    c->route.status = (RobotRouteStatus){'B', action, ROUTE_WAIT};
    s->line.state = ROBOT_LINE_AMBIGUOUS;
    assert(step(c, s, w, t).mode == ROBOT_FOLLOWING);
    assert(c->route.status.stage == ROUTE_WAIT);
    s->range.timestamp_ms = t + ROBOT_ROUTE_CONFIRM_MS;
    assert(robot_control_with_wheels(c, s, t + ROBOT_ROUTE_CONFIRM_MS, true, w).mode == ROBOT_FOLLOWING);
    /* Re-reading one cached line sample can't confirm a junction. */
    uint32_t after = t + ROBOT_ROUTE_CONFIRM_MS;
    RobotDecision d = step(c, s, w, after);
    assert(c->route.status.stage == ROUTE_ENTER && d.mode == ROBOT_JUNCTION);
    assert(d.left_duty > 0 && d.right_duty > 0);
}

static void test_manoeuvre(uint8_t action)
{
    RobotControl c = {.started = true};
    RobotSnapshot s = track();
    RobotWheels w = {.valid = true};
    uint32_t now = UINT32_MAX - 5;
    junction(&c, &s, &w, now, action);
    now += ROBOT_ROUTE_CONFIRM_MS;
    int32_t mm = ROBOT_ROUTE_ENTRY_MM + (action == ROUTE_FORWARD ? ROBOT_ROUTE_EXIT_MM : 0);
    w.left = encoder_distance_target_counts(mm, LEFT_ENCODER_COUNTS_PER_REV);
    w.right = encoder_distance_target_counts(mm, RIGHT_ENCODER_COUNTS_PER_REV) - 1;
    s.line.state = ROBOT_LINE_FOUND;
    RobotDecision d = step(&c, &s, &w, now += 10);
    assert(c.route.status.stage == ROUTE_ENTER && d.left_duty == 0 && d.right_duty > 0);
    ++w.right;
    d = step(&c, &s, &w, now += 10);
    if (action == ROUTE_FORWARD) {
        assert(c.route.status.stage == ROUTE_DONE && d.mode == ROBOT_FOLLOWING);
        assert(d.left_duty > 0 && d.right_duty > 0);
    } else {
        assert(c.route.status.stage == ROUTE_SETTLE_TURN);
        both_stopped(d, ROBOT_JUNCTION);
        ++w.left; /* coast counts should not count toward the pivot */
        both_stopped(step(&c, &s, &w, now += 10), ROBOT_JUNCTION);
        both_stopped(step(&c, &s, &w, now + ROBOT_ROUTE_SETTLE_MS - 1), ROBOT_JUNCTION);
        d = step(&c, &s, &w, now += ROBOT_ROUTE_SETTLE_MS);
        assert(c.route.status.stage == ROUTE_TURN);
        int left_dir = action == ROUTE_RIGHT ? 1 : -1;
        assert(d.left_duty == left_dir * ROBOT_ROUTE_TURN_DUTY && d.right_duty == -d.left_duty);
        int angle = action == ROUTE_AROUND ? 180000 : 90000;
        w.left += left_dir * encoder_turn_target_counts(angle, LEFT_ENCODER_COUNTS_PER_REV);
        w.right -= left_dir * encoder_turn_target_counts(angle, RIGHT_ENCODER_COUNTS_PER_REV);
        both_stopped(step(&c, &s, &w, now += 10), ROBOT_JUNCTION);
        assert(c.route.status.stage == ROUTE_SETTLE_EXIT);
        assert(step(&c, &s, &w, now += ROBOT_ROUTE_SETTLE_MS).mode == ROBOT_FOLLOWING);
        assert(c.route.status.stage == ROUTE_DONE);
    }
    s.line.state = ROBOT_LINE_AMBIGUOUS;
    assert(step(&c, &s, &w, now + 100).mode == ROBOT_FOLLOWING); /* no second turn */
    assert(c.route.status.stage == ROUTE_DONE);
}

static void test_late_scan(uint8_t ch, uint8_t action)
{
    RobotControl c = {.started = true};
    RobotSnapshot s = track();
    RobotWheels w = {.valid = true};
    assert(junction_route_action(ch) == action);
    s.line.state = ROBOT_LINE_AMBIGUOUS;
    s.line.barcode_char = ch;
    s.line.barcode_seq = 1;
    assert(step(&c, &s, &w, 1000).mode == ROBOT_FOLLOWING);
    assert(c.route.status.stage == ROUTE_WAIT);
    assert(step(&c, &s, &w, 1040).mode == ROBOT_FOLLOWING);
    assert(!c.route.candidate); /* scan completed while already on this crossing */
    s.line.state = ROBOT_LINE_FOUND;
    step(&c, &s, &w, 1040 + ROBOT_CROSSING_EXIT_MS);
    s.line.state = ROBOT_LINE_AMBIGUOUS;
    assert(step(&c, &s, &w, 1200).mode == ROBOT_FOLLOWING);
    assert(step(&c, &s, &w, 1200 + ROBOT_ROUTE_CONFIRM_MS).mode == ROBOT_JUNCTION);
}

static void test_safety(void)
{
    RobotControl c = {.started = true};
    RobotSnapshot s = track();
    RobotWheels w = {.valid = true};
    c.route.status = (RobotRouteStatus){'B', ROUTE_LEFT, ROUTE_WAIT};
    s.line.error = -1000;
    assert(step(&c, &s, &w, 1000).mode == ROBOT_FOLLOWING);
    assert(!c.route.candidate && c.route.status.stage == ROUTE_WAIT); /* single edge */
    s.line.error = 0;
    s.range.state = ROBOT_RANGE_BLOCKED;
    both_stopped(step(&c, &s, &w, 1010), ROBOT_OBSTACLE_HOLD);
    assert(c.route.status.stage == ROUTE_IDLE); /* cancel before entry */

    s = track();
    step(&c, &s, &w, 1020);
    junction(&c, &s, &w, 1100, ROUTE_LEFT);
    const uint32_t now = 1100 + ROBOT_ROUTE_CONFIRM_MS;
    RobotControl trial = c;
    both_stopped(step(&trial, &s, &w, now + ROBOT_ROUTE_ENTRY_TIMEOUT_MS), ROBOT_LINE_WAIT);
    assert(trial.route.status.stage == ROUTE_ABORTED);
    trial = c;
    w.valid = false;
    both_stopped(step(&trial, &s, &w, now + 10), ROBOT_LINE_WAIT);
    assert(trial.route.status.stage == ROUTE_ABORTED);
    w.valid = true;
    trial = c;
    s.range.timestamp_ms = now - ROBOT_RANGE_MAX_AGE_MS;
    s.line.timestamp_ms = now + 10;
    both_stopped(robot_control_with_wheels(&trial, &s, now + 10, true, &w), ROBOT_FAULT_STOP);
    assert(trial.route.status.stage == ROUTE_ABORTED && (trial.latched & ROBOT_FAULT_RANGE));
    trial = c;
    both_stopped(robot_control_with_wheels(&trial, &s, now + 10, false, &w), ROBOT_DISARMED);
    assert(trial.route.status.stage == ROUTE_ABORTED);

    s.range.state = ROBOT_RANGE_BLOCKED;
    both_stopped(step(&c, &s, &w, now + 10), ROBOT_OBSTACLE_HOLD);
    s.range.state = ROBOT_RANGE_CLEAR;
    both_stopped(step(&c, &s, &w, now + 20), ROBOT_LINE_WAIT); /* never resume a partial turn */
    assert(c.route.status.stage == ROUTE_ABORTED);
}

int main(void)
{
    test_scan();
    assert(junction_route_action('*') == ROUTE_NONE);
    static const struct { uint8_t ch, action; } routes[] = {
#define ROBOT_BARCODE_ROUTE(ch, action) {ch, ROUTE_##action},
#include "../../config/barcode_routes.def"
#undef ROBOT_BARCODE_ROUTE
        {0, ROUTE_NONE},
    };
    for (unsigned i = 0; routes[i].ch; ++i) test_late_scan(routes[i].ch, routes[i].action);
    for (unsigned action = ROUTE_LEFT; action <= ROUTE_FORWARD; ++action) test_manoeuvre(action);
    test_safety();
    puts("Barcode junction route tests passed.");
}
