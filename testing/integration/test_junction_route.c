#include <assert.h>
#include <stdio.h>
#include "subsystem2/junction_route.h"
#include "subsystem3/barcode_decode.h"

#define NARROW_COUNTS 36u /* per wheel, ~2.5 mm of forward travel */
typedef struct {
    BarcodeDecoder decoder;
    uint32_t count, time;
    unsigned detections;
    char last;
    int8_t direction;
} Scan;

static void scan_init(Scan *s, uint32_t count, uint32_t time)
{
    *s = (Scan){.count = count, .time = time};
    barcode_decode_init(&s->decoder, 210, 3300); /* line_sensors.c: GP28 calibration */
}

static void sample(Scan *s, uint16_t raw, unsigned advance)
{
    s->time += ROBOT_LINE_PERIOD_MS * 1000u;
    s->count += advance;
    if (barcode_decode_sample(&s->decoder, raw, s->time, (int32_t)s->count, (int32_t)s->count, true)) {
        s->last = s->decoder.frame.character;
        s->direction = s->decoder.frame.direction;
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
    static const char *const letters = "*DXYZ";
    static const char *const patterns[] = {"nwnnwnwnn", "nnnnwwnnw", "nwnnwnnnw", "wwnnwnnnn", "nwwnwnnnn"};
    const char *p = 0;
    for (unsigned i = 0; letters[i]; ++i)
        if (letters[i] == c) p = patterns[i];
    assert(p);
    for (unsigned i = 0; i < 9; ++i) {
        bool wide = p[reverse ? 8u - i : i] == 'w';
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
    Scan s;
    scan_init(&s, INT32_MAX - 10, UINT32_MAX - 10000);
    band(&s, 210, NARROW_COUNTS * 12);
    symbol(&s, '*', false);
    band(&s, 210, NARROW_COUNTS);
    symbol(&s, 'D', false);
    band(&s, 210, NARROW_COUNTS);
    assert(s.detections == 0); /* bare character isn't a route frame */
    symbol(&s, '*', false);
    band(&s, 210, NARROW_COUNTS);
    for (unsigned tick = 0; tick < 150; ++tick) sample(&s, 210, 0);
    assert(s.detections == 0); /* a pause can't replace the trailing white margin */
    band(&s, 210, NARROW_COUNTS * 11);
    assert(s.detections == 1 && s.last == 'D' && s.direction == 1);
    band(&s, 210, NARROW_COUNTS * 12);
    assert(s.detections == 1); /* no re-send from persistent sensor state */

    /* Decoder fixtures: recognition is independent of the editable route map.
     * The manoeuvre tests below exercise all configured actions. */
    static const char cards[] = "DXYZ";
    for (unsigned i = 0; cards[i]; ++i) {
        for (unsigned reverse = 0; reverse <= 1; ++reverse) {
            scan_init(&s, 0, 0);
            band(&s, 210, NARROW_COUNTS * 12);
            symbol(&s, '*', reverse);
            band(&s, 210, NARROW_COUNTS);
            symbol(&s, cards[i], reverse);
            band(&s, 210, NARROW_COUNTS);
            symbol(&s, '*', reverse);
            band(&s, 210, NARROW_COUNTS * 12);
            assert(s.detections == 1 && s.last == cards[i] && s.direction == (reverse ? -1 : 1));
        }
    }

    /* Multi-character payload, not a route command. */
    scan_init(&s, 0, 0);
    band(&s, 210, NARROW_COUNTS * 12);
    symbol(&s, '*', false);
    band(&s, 210, NARROW_COUNTS);
    symbol(&s, 'X', false);
    band(&s, 210, NARROW_COUNTS);
    symbol(&s, 'D', false);
    band(&s, 210, NARROW_COUNTS);
    symbol(&s, '*', false);
    band(&s, 210, NARROW_COUNTS * 12);
    assert(s.detections == 0);

    scan_init(&s, 0, 0);
    band(&s, 210, NARROW_COUNTS * 12);
    symbol(&s, '*', false);
    band(&s, 210, NARROW_COUNTS);
    s.time += 30000; /* acquisition gap invalidates the partial scan */
    symbol(&s, 'Z', false);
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
    s->line.junction_recent = true;
    RobotDecision d = step(c, s, w, t); /* first confirmed crossbar commits */
    assert(c->route.status.stage == ROUTE_ENTER && d.mode == ROBOT_JUNCTION);
    assert(d.left_duty > 0 && d.right_duty > 0);
}

static void test_manoeuvre(uint8_t ch, uint8_t action)
{
    RobotControl c = {.started = true};
    RobotSnapshot s = track();
    RobotWheels w = {.valid = true};
    uint32_t now = UINT32_MAX - 5;
    if (ch) {
        s.line.barcode_char = ch;
        s.line.barcode_seq = 1;
        assert(step(&c, &s, &w, now - 10).mode == ROBOT_FOLLOWING);
    }
    s.line.state = ROBOT_LINE_AMBIGUOUS;
    assert(step(&c, &s, &w, now - 2).mode == ROBOT_LINE_WAIT); /* raw only; don't consume the choice */
    s.line.junction_recent = true;
    assert(step(&c, &s, &w, now).mode == ROBOT_JUNCTION);
    assert(c.route.status.stage == ROUTE_ENTER && c.route.status.action == action);
    int32_t mm = ROBOT_ROUTE_ENTRY_MM + (action == ROUTE_FORWARD ? ROBOT_ROUTE_EXIT_MM : 0);
    w.left = encoder_distance_target_counts(mm, LEFT_ENCODER_COUNTS_PER_REV);
    w.right = encoder_distance_target_counts(mm, RIGHT_ENCODER_COUNTS_PER_REV) - 1;
    s.line.junction_recent = false;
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
        /* Cover an unusually early return and a normal, slightly late return. */
        int angle = action == ROUTE_AROUND ? (ch ? 120000 : 185000) :
                    action == ROUTE_LEFT ? (ch ? 75000 : 105000) : 90000;
        w.left += left_dir * encoder_turn_target_counts(angle, LEFT_ENCODER_COUNTS_PER_REV);
        w.right -= left_dir * encoder_turn_target_counts(angle, RIGHT_ENCODER_COUNTS_PER_REV);
        if (action == ROUTE_LEFT || action == ROUTE_AROUND) {
            d = step(&c, &s, &w, now += 10);
            assert(c.route.status.stage == ROUTE_ALIGN_UTURN);
            int sweep = action == ROUTE_AROUND ? ROBOT_UTURN_ALIGN_DUTY : ROBOT_BRANCH_ALIGN_DUTY;
            assert(d.left_duty == -sweep && d.right_duty == sweep);
            RobotControl missing_line = c;
            int search_limit = action == ROUTE_LEFT ? ROBOT_LEFT_ALIGN_LIMIT_MDEG : ROBOT_UTURN_ALIGN_LIMIT_MDEG;
            RobotWheels limit = {
                .left = c.route.origin[0] - encoder_turn_target_counts(search_limit, LEFT_ENCODER_COUNTS_PER_REV),
                .right = w.right, /* one wheel at the limit cuts power to both */
                .valid = true};
            both_stopped(step(&missing_line, &s, &limit, now + 10), ROBOT_LINE_WAIT);
            assert(missing_line.route.status.stage == ROUTE_ABORTED);
            RobotControl rotating = c;
            s.range.state = ROBOT_RANGE_PIVOT;
            s.range.distance_cm = 6; /* healthy side echo is NOT a forward clearance */
            d = step(&rotating, &s, &w, now + 10);
            if (action == ROUTE_AROUND) {
                assert(d.mode == ROBOT_JUNCTION && d.left_duty == -sweep && d.right_duty == sweep);
                s.range.error = 1;
                both_stopped(step(&rotating, &s, &w, now + 20), ROBOT_FAULT_STOP);
                s.range.error = 0;
            } else both_stopped(d, ROBOT_OBSTACLE_HOLD);
            s.range.distance_cm = 100;
            RobotControl interrupted = c;
            s.range.state = ROBOT_RANGE_BLOCKED;
            both_stopped(step(&interrupted, &s, &w, now + 10), ROBOT_OBSTACLE_HOLD);
            assert(interrupted.route.status.stage == ROUTE_ABORTED);
            s.range.state = ROBOT_RANGE_CLEAR;
            /* First GP26 contact must not stop the pivot short. Exercise the
             * live GP27 trigger and an entire crossing between motor ticks. */
            s.line.black_mask = s.line.edge_mask = 1;
            s.line.edge_ms = now + 2;
            s.line.error = -800;
            assert(step(&c, &s, &w, now += 10).left_duty == -sweep);
            s.line.black_mask = ch ? 2 : 0;
            s.line.edge_mask = 2;
            s.line.edge_ms = now + 2;
            s.line.error = ch ? 800 : 0;
            d = step(&c, &s, &w, now += 10);
            if (action == ROUTE_AROUND) {
                both_stopped(d, ROBOT_JUNCTION); /* no extra rotation on the return-line tick */
                assert(c.route.status.stage == ROUTE_SETTLE_EXIT);
            } else {
                assert(c.route.status.stage == ROUTE_OVERSHOOT_UTURN);
                assert(d.left_duty == -ROBOT_LEFT_OVERSHOOT_DUTY && d.right_duty == -d.left_duty);
                RobotControl jammed = c;
                both_stopped(step(&jammed, &s, &w, c.route.since + ROBOT_ROUTE_TURN_TIMEOUT_MS), ROBOT_LINE_WAIT);
                assert(jammed.route.status.stage == ROUTE_ABORTED);
                w.left -= encoder_turn_target_counts(ROBOT_LEFT_OVERSHOOT_MDEG, LEFT_ENCODER_COUNTS_PER_REV);
                d = step(&c, &s, &w, now += 10);
                assert(!d.left_duty && d.right_duty == ROBOT_LEFT_OVERSHOOT_DUTY);
                w.right += encoder_turn_target_counts(ROBOT_LEFT_OVERSHOOT_MDEG, RIGHT_ENCODER_COUNTS_PER_REV);
            }
        } else { /* clockwise: nominal 90 degrees on white is not success */
            d = step(&c, &s, &w, now += 10);
            assert(c.route.status.stage == ROUTE_ALIGN_UTURN && d.left_duty == ROBOT_BRANCH_ALIGN_DUTY && d.right_duty == -d.left_duty);
            RobotControl missing = c;
            RobotWheels limit = w;
            limit.left = c.route.origin[0] + encoder_turn_target_counts(ROBOT_LEFT_ALIGN_LIMIT_MDEG, LEFT_ENCODER_COUNTS_PER_REV);
            both_stopped(step(&missing, &s, &limit, now + 10), ROBOT_LINE_WAIT);
            assert(missing.route.status.stage == ROUTE_ABORTED);
            s.line.black_mask = ch ? 2 : 0; /* GP27 leads, or both passed between motor ticks */
            s.line.edge_mask = ch ? 2 : 1;
            s.line.edge_ms = now + 2;
            s.line.error = ch ? 800 : 0;
        }
        both_stopped(step(&c, &s, &w, now += 10), ROBOT_JUNCTION);
        assert(c.route.status.stage == ROUTE_SETTLE_EXIT);
        s.line.black_mask = 0;
        s.line.error = 0;
        s.line.edge_mask = 0; /* no retained tape evidence required after the overshoot */
        if (action == ROUTE_AROUND) {
            s.range.state = ROBOT_RANGE_PIVOT;
            both_stopped(step(&c, &s, &w, now += ROBOT_ROUTE_SETTLE_MS), ROBOT_JUNCTION);
            assert(c.route.status.stage == ROUTE_SETTLE_EXIT);
            RobotControl blocked_exit = c;
            s.range.state = ROBOT_RANGE_BLOCKED;
            both_stopped(step(&blocked_exit, &s, &w, now + 10), ROBOT_OBSTACLE_HOLD);
            s.range.state = ROBOT_RANGE_CLEAR;
        }
        d = step(&c, &s, &w, now += ROBOT_ROUTE_SETTLE_MS);
        {
            bool cw = action == ROUTE_RIGHT;
            assert(c.route.status.stage == (cw ? ROUTE_WIGGLE_LEFT : ROUTE_WIGGLE_RIGHT));
            assert((cw ? d.right_duty : d.left_duty) == ROBOT_UTURN_WIGGLE_DUTY && !(cw ? d.left_duty : d.right_duty));
            RobotControl stuck = c;
            both_stopped(step(&stuck, &s, &w, now + ROBOT_UTURN_WIGGLE_MS), ROBOT_LINE_WAIT);
            assert(stuck.route.status.stage == ROUTE_ABORTED);
            if (!ch) {
                if (cw) w.right += encoder_distance_target_counts(ROBOT_UTURN_WIGGLE_MM, RIGHT_ENCODER_COUNTS_PER_REV);
                else w.left += encoder_distance_target_counts(ROBOT_UTURN_WIGGLE_MM, LEFT_ENCODER_COUNTS_PER_REV);
                d = step(&c, &s, &w, now += 10);
                assert(c.route.status.stage == (cw ? ROUTE_WIGGLE_RIGHT : ROUTE_WIGGLE_LEFT));
                assert((cw ? d.left_duty : d.right_duty) == ROBOT_UTURN_WIGGLE_DUTY && !(cw ? d.right_duty : d.left_duty));
                RobotControl no_tape = c;
                RobotWheels limit = w;
                if (cw) limit.left += encoder_distance_target_counts(2 * ROBOT_UTURN_WIGGLE_MM, LEFT_ENCODER_COUNTS_PER_REV);
                else limit.right += encoder_distance_target_counts(2 * ROBOT_UTURN_WIGGLE_MM, RIGHT_ENCODER_COUNTS_PER_REV);
                both_stopped(step(&no_tape, &s, &limit, now + 10), ROBOT_LINE_WAIT);
                assert(no_tape.route.status.stage == ROUTE_ABORTED);
                RobotControl blocked = c;
                s.range.state = ROBOT_RANGE_BLOCKED;
                both_stopped(step(&blocked, &s, &w, now + 10), ROBOT_OBSTACLE_HOLD);
                assert(blocked.route.status.stage == ROUTE_ABORTED);
                s.range.state = ROBOT_RANGE_CLEAR;
            }
            s.line.black_mask = ch ? 1 : 2;
            s.line.error = ch ? -600 : 600;
            s.line.junction_recent = true; /* retained crossing must not mask live steering */
            d = step(&c, &s, &w, now += 10);
            assert(d.left_duty != d.right_duty);
            s.line.junction_recent = false;
            s.line.black_mask = 0;
            s.line.error = 0;
        }
        assert(d.mode == ROBOT_FOLLOWING && c.route.status.stage == ROUTE_DONE);
    }
    s.line.state = ROBOT_LINE_AMBIGUOUS;
    s.line.junction_recent = true;
    assert(step(&c, &s, &w, now + 100).mode == ROBOT_FOLLOWING); /* no second turn */
    assert(c.route.status.stage == ROUTE_DONE);
    /* After reacquiring the line, a different junction with no fresh scan
     * uses the configured fallback, not the instruction already consumed. */
    s.line.state = ROBOT_LINE_FOUND;
    s.line.junction_recent = false;
    step(&c, &s, &w, now + 110);
    if (action != ROUTE_FORWARD) {
        s.line.error = 450; /* drift just after leaving the crossbar */
        d = step(&c, &s, &w, now + 115);
        assert(d.mode == ROBOT_FOLLOWING && d.left_duty != d.right_duty);
    }
    s.line.junction_recent = true;
    assert(step(&c, &s, &w, now + 120).mode == ROBOT_JUNCTION);
    assert(c.route.status.stage == ROUTE_ENTER && c.route.status.action == ROBOT_JUNCTION_DEFAULT_ACTION);
}

static void test_detection_tick_scan(uint8_t ch, uint8_t action)
{
    RobotControl c = {.started = true};
    RobotSnapshot s = track();
    RobotWheels w = {.valid = true};
    assert(junction_route_action(ch) == action);
    s.line.state = ROBOT_LINE_AMBIGUOUS;
    s.line.junction_recent = true;
    s.line.barcode_char = ch;
    s.line.barcode_seq = 1;
    assert(step(&c, &s, &w, 1000).mode == ROBOT_JUNCTION);
    assert(c.route.status.stage == ROUTE_ENTER && c.route.status.action == action);
    ++s.line.barcode_seq;
    s.line.barcode_char = ch == 'D' ? 'X' : 'D'; /* cannot replace an instruction once entry starts */
    assert(step(&c, &s, &w, 1010).mode == ROBOT_JUNCTION);
    assert(c.route.status.action == action);
}

static void test_safety(void)
{
    RobotControl c = {.started = true};
    RobotSnapshot s = track();
    RobotWheels w = {.valid = true};
    RobotControl missing = c;
    s.line.state = ROBOT_LINE_AMBIGUOUS;
    s.line.junction_recent = true;
    both_stopped(step(&missing, &s, NULL, 990), ROBOT_LINE_WAIT);
    assert(missing.route.status.stage == ROUTE_ABORTED);
    s.line.state = ROBOT_LINE_FOUND;
    s.line.junction_recent = false;
    c.route.status = (RobotRouteStatus){'B', ROUTE_LEFT, ROUTE_WAIT};
    s.line.error = -1000;
    RobotDecision approach = step(&c, &s, &w, 1000);
    assert(approach.mode == ROBOT_FOLLOWING && approach.left_duty == approach.right_duty);
    assert(!c.crossing_pending && c.route.status.stage == ROUTE_WAIT); /* single edge */
    s.line.error = 0;
    s.range.state = ROBOT_RANGE_BLOCKED;
    both_stopped(step(&c, &s, &w, 1010), ROBOT_OBSTACLE_HOLD);
    assert(c.route.status.stage == ROUTE_IDLE); /* cancel before entry */

    s = track();
    step(&c, &s, &w, 1020);
    junction(&c, &s, &w, 1100, ROUTE_LEFT);
    const uint32_t now = 1100;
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
#define ROBOT_JUNCTION_DEFAULT(action)
#define ROBOT_BARCODE_ROUTE(ch, action) {ch, ROUTE_##action},
#include "../../config/barcode_routes.def"
#undef ROBOT_BARCODE_ROUTE
#undef ROBOT_JUNCTION_DEFAULT
        {0, ROUTE_NONE},
    };
    for (unsigned i = 0; routes[i].ch; ++i) {
        test_detection_tick_scan(routes[i].ch, routes[i].action);
        test_manoeuvre(routes[i].ch, routes[i].action);
    }
    test_manoeuvre(0, ROBOT_JUNCTION_DEFAULT_ACTION);
    test_safety();
    puts("Barcode junction route tests passed.");
}
