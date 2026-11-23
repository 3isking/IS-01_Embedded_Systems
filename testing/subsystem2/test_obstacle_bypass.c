/* Host tests for the obstacle bypass state machine (pure policy).
 * Run with: bash tools/test_robot.sh
 */
#include <assert.h>
#include <stdio.h>
#include "../../app_program/subsystem2/obstacle_bypass.h"

/* Simple plant: counts follow the commanded duty. */
typedef struct { int32_t l, r; uint32_t t; } Sim;

static BypassInput ok_input(const Sim *s)
{
    return (BypassInput){.left = s->l, .right = s->r, .encoder_valid = true,
                         .range_clear = true};
}
static RobotDecision tick(ObstacleBypass *b, Sim *s, BypassInput in)
{
    in.left = s->l; in.right = s->r;
    RobotDecision d = bypass_step(b, &in, s->t);
    s->l += d.left_duty * 3;
    s->r += d.right_duty * 3;
    s->t += 10;
    return d;
}
static ObstacleBypass started(uint8_t side, Sim *s)
{
    ObstacleBypass b;
    assert(bypass_start(&b, side, 18, 15, 9, s->t, s->l, s->r));
    return b;
}
/* Run with healthy inputs until the phase changes. */
static void run_phase(ObstacleBypass *b, Sim *s)
{
    uint8_t p = b->phase;
    for (int i = 0; i < 2000 && b->phase == p; ++i) tick(b, s, ok_input(s));
    assert(b->phase != p);
}
/* Wait out the stopped pause between phases. */
static void settle(ObstacleBypass *b, Sim *s)
{
    for (int i = 0; i < 200 && b->settling; ++i) {
        RobotDecision d = tick(b, s, ok_input(s));
        if (b->settling) assert(!d.left_duty && !d.right_duty);
    }
    assert(!b->settling);
}

int main(void)
{
    Sim s = {0};
    ObstacleBypass b;
    RobotDecision d;

    /* Plan: bad side / zero / huge shift refuse to start */
    assert(!bypass_start(&b, 0, 18, 15, 9, 0, 0, 0) && b.why == BP_WHY_BAD_PLAN);
    assert(!bypass_active(&b));
    /* Move size is clamped, never refused: 5 cm min, 40 cm max at 45 deg */
    assert(bypass_start(&b, BP_SIDE_LEFT, 0, 15, 9, 0, 0, 0));
    assert(b.out_mm == (ROBOT_BYPASS_MIN_SHIFT_CM * 10000 + 706) / 707);
    assert(bypass_start(&b, BP_SIDE_LEFT, ROBOT_BYPASS_MAX_SHIFT_CM + 30, 15, 9, 0, 0, 0));
    assert(b.out_mm == (ROBOT_BYPASS_MAX_SHIFT_CM * 10000 + 706) / 707);

    /* Leg lengths: 18 cm sideways at 45 deg = 255 mm; pass covers the rest */
    b = started(BP_SIDE_LEFT, &s);
    assert(b.out_mm == 255);
    int32_t want_pass = (15 + 9) * 10 + ROBOT_BYPASS_US_TO_AXLE_MM +
                        ROBOT_BYPASS_MARGIN_MM - 255 * 707 / 1000;
    if (want_pass < ROBOT_BYPASS_MIN_PASS_MM) want_pass = ROBOT_BYPASS_MIN_PASS_MM;
    assert(b.pass_mm == want_pass);
    /* A far, deep obstacle is not clamped: the margin applies in full */
    assert(bypass_start(&b, BP_SIDE_LEFT, 18, 25, 20, 0, 0, 0));
    assert(b.pass_mm == (25 + 20) * 10 + ROBOT_BYPASS_US_TO_AXLE_MM +
                        ROBOT_BYPASS_MARGIN_MM - 255 * 707 / 1000);
    b = started(BP_SIDE_LEFT, &s);

    /* LEFT pivots counterclockwise first, RIGHT clockwise; pivots ignore BLOCKED */
    BypassInput blocked = ok_input(&s);
    blocked.range_clear = false;
    d = tick(&b, &s, blocked);
    assert(d.left_duty < 0 && d.right_duty > 0 && d.mode == ROBOT_BYPASSING);
    s = (Sim){0};
    b = started(BP_SIDE_RIGHT, &s);
    d = tick(&b, &s, blocked);
    assert(d.left_duty > 0 && d.right_duty < 0);

    /* Full LEFT run: every phase in order, line found in LEG_IN, then done */
    s = (Sim){0};
    b = started(BP_SIDE_LEFT, &s);
    const uint8_t order[] = {BP_LEG_OUT, BP_PIVOT_PASS, BP_LEG_PASS, BP_PIVOT_IN, BP_LEG_IN};
    for (unsigned i = 0; i < sizeof order; ++i) {
        run_phase(&b, &s);
        assert(b.phase == order[i]);
    }
    /* Forward legs: both wheels forward; the return pivot turns right */
    settle(&b, &s);
    d = tick(&b, &s, ok_input(&s));
    assert(d.left_duty == ROBOT_BYPASS_DUTY && d.right_duty == ROBOT_BYPASS_DUTY);
    BypassInput line = ok_input(&s);
    line.line_seen = true;
    tick(&b, &s, line);
    assert(b.phase == BP_CROSS && !b.settling);    /* sensors on tape, axle not yet */
    int32_t cross_start = s.l;
    d = tick(&b, &s, line);                        /* drives straight over the tape */
    assert(d.left_duty == ROBOT_BYPASS_DUTY && d.right_duty == ROBOT_BYPASS_DUTY);
    run_phase(&b, &s);
    assert(b.phase == BP_ALIGN);
    assert(s.l - cross_start >=
           encoder_distance_target_counts(ROBOT_BYPASS_SENSOR_TO_AXLE_MM, LEFT_ENCODER_COUNTS_PER_REV));
    /* ALIGN pivots back toward the line heading and hands over as soon as
     * a sensor reaches the tape: black at first (ignored) -> white -> black */
    while (b.settling) {                           /* tape still under a sensor */
        d = tick(&b, &s, line);
        assert(b.settling ? !d.left_duty && !d.right_duty : d.left_duty < 0);
    }
    d = tick(&b, &s, line);
    assert(d.left_duty < 0 && d.right_duty > 0 && b.align_stage == 0);
    for (int i = 0; i < 3; ++i) d = tick(&b, &s, ok_input(&s));
    assert(b.align_stage == 1 && d.left_duty < 0);
    d = tick(&b, &s, line);
    assert(b.phase == BP_DONE && !bypass_active(&b) && !d.left_duty && !d.right_duty);

    /* ALIGN never sees the tape: hand over at ANGLE + ALIGN_EXTRA */
    s = (Sim){0};
    b = started(BP_SIDE_RIGHT, &s);
    while (b.phase != BP_LEG_IN) run_phase(&b, &s);
    settle(&b, &s);
    tick(&b, &s, line);
    run_phase(&b, &s);
    assert(b.phase == BP_ALIGN);
    int32_t align_start = s.l;   /* RIGHT side aligns clockwise: left wheel forward */
    run_phase(&b, &s);
    assert(b.phase == BP_DONE);
    assert(s.l - align_start >= encoder_turn_target_counts(
        ROBOT_BYPASS_ANGLE_MDEG + ROBOT_BYPASS_ALIGN_EXTRA_MDEG, LEFT_ENCODER_COUNTS_PER_REV));

    /* Forward leg pauses on BLOCKED (zero duty, progress kept)... */
    s = (Sim){0};
    b = started(BP_SIDE_LEFT, &s);
    run_phase(&b, &s);
    assert(b.phase == BP_LEG_OUT);
    settle(&b, &s);
    for (int i = 0; i < 20; ++i) tick(&b, &s, ok_input(&s));
    int32_t moved = s.l;
    d = tick(&b, &s, blocked);
    assert(!d.left_duty && !d.right_duty && b.paused && b.phase == BP_LEG_OUT);
    d = tick(&b, &s, ok_input(&s));
    assert(d.left_duty > 0 && s.l > moved);        /* resumes, same leg */
    /* ...and aborts if BLOCKED lasts too long */
    for (uint32_t t = 0; t <= ROBOT_BYPASS_BLOCKED_MAX_MS + 10; t += 10)
        tick(&b, &s, blocked);
    assert(b.phase == BP_ABORT && b.why == BP_WHY_BLOCKED);

    /* Paused time does not count toward the phase timeout */
    s = (Sim){0};
    b = started(BP_SIDE_LEFT, &s);
    run_phase(&b, &s);
    for (int k = 0; k < 4; ++k) {   /* 4 x 1.9 s blocked > 6 s timeout */
        for (uint32_t t = 0; t < ROBOT_BYPASS_BLOCKED_MAX_MS - 100; t += 10)
            tick(&b, &s, blocked);
        tick(&b, &s, ok_input(&s));
    }
    assert(b.phase == BP_LEG_OUT || b.phase == BP_PIVOT_PASS);

    /* Immediate aborts */
    struct { BypassInput in; uint8_t why; } cases[5];
    for (unsigned i = 0; i < 5; ++i) cases[i].in = ok_input(&s);
    cases[0].in.range_fault = true;     cases[0].why = BP_WHY_RANGE_FAULT;
    cases[1].in.stop_requested = true;  cases[1].why = BP_WHY_STOP;
    cases[2].in.encoder_valid = false;  cases[2].why = BP_WHY_ENCODER;
    cases[3].in.range_fault = true; cases[3].in.stop_requested = true;
    cases[3].why = BP_WHY_STOP;         /* stop is checked first */
    cases[4].in.encoder_valid = false; cases[4].in.range_fault = true;
    cases[4].why = BP_WHY_ENCODER;
    for (unsigned i = 0; i < 5; ++i) {
        s = (Sim){0};
        b = started(BP_SIDE_LEFT, &s);
        d = tick(&b, &s, cases[i].in);
        assert(!d.left_duty && !d.right_duty);
        assert(b.phase == BP_ABORT && b.why == cases[i].why);
    }

    /* Wheel turning the wrong way */
    s = (Sim){0};
    b = started(BP_SIDE_LEFT, &s);
    BypassInput wrong = ok_input(&s);
    wrong.left = MOTOR_ENCODER_WRONG_DIRECTION_COUNTS + 1; /* left should go backwards */
    bypass_step(&b, &wrong, 0);
    assert(b.phase == BP_ABORT && b.why == BP_WHY_WRONG_DIRECTION);

    /* Phase change with the wheels still coasting the old way (HW: turned,
     * then stopped): after the left pivot the left wheel rolls on backwards
     * well past the wrong-direction limit. The car must wait stopped, then
     * drive the leg measured from where it came to rest. */
    s = (Sim){0};
    b = started(BP_SIDE_LEFT, &s);
    run_phase(&b, &s);
    assert(b.phase == BP_LEG_OUT && b.settling);
    for (uint32_t t = 0; t < ROBOT_BYPASS_SETTLE_MS + 100u; t += 10) { /* still rolling */
        s.l -= 10; s.r += 10;
        d = tick(&b, &s, ok_input(&s));
        assert(!d.left_duty && !d.right_duty && b.phase == BP_LEG_OUT && b.settling);
    }
    int32_t rest = s.l;
    tick(&b, &s, ok_input(&s));                 /* first still sample */
    d = tick(&b, &s, ok_input(&s));
    assert(!b.settling && d.left_duty == ROBOT_BYPASS_DUTY && d.right_duty == ROBOT_BYPASS_DUTY);
    run_phase(&b, &s);
    assert(b.phase == BP_PIVOT_PASS);
    assert(s.l - rest >= encoder_distance_target_counts(b.out_mm, LEFT_ENCODER_COUNTS_PER_REV));
    /* Counts that never settle (noise): start anyway after the maximum */
    s = (Sim){0};
    b = started(BP_SIDE_LEFT, &s);
    run_phase(&b, &s);
    for (uint32_t t = 0; t <= ROBOT_BYPASS_SETTLE_MAX_MS && b.settling; t += 10) {
        s.l -= 1;
        tick(&b, &s, ok_input(&s));
    }
    assert(!b.settling && b.phase == BP_LEG_OUT);

    /* Stalled wheels: phase timeout */
    s = (Sim){0};
    b = started(BP_SIDE_LEFT, &s);
    for (uint32_t t = 0; t <= ROBOT_BYPASS_PHASE_TIMEOUT_MS; t += 10) {
        BypassInput in = ok_input(&s);
        bypass_step(&b, &in, t);    /* counts never move */
    }
    assert(b.phase == BP_ABORT && b.why == BP_WHY_TIMEOUT);

    /* Slow robot (~27 mm/s): the long pass leg must finish, not time out
     * at the fixed 6 s pivot limit (HW: aborted mid-pass, then drove off) */
    s = (Sim){0};
    assert(bypass_start(&b, BP_SIDE_LEFT, 18, 25, 20, s.t, s.l, s.r)); /* long pass leg */
    while (b.phase != BP_LEG_PASS) run_phase(&b, &s);
    uint32_t pass_start = s.t;
    while (b.phase == BP_LEG_PASS) {
        BypassInput in = ok_input(&s);
        d = bypass_step(&b, &in, s.t);
        s.l += d.left_duty ? 4 : 0;     /* 4 counts/10 ms ~ 27 mm/s */
        s.r += d.right_duty ? 4 : 0;
        s.t += 10;
        assert(s.t - pass_start < 60000);
    }
    assert(b.phase == BP_PIVOT_IN);
    assert(s.t - pass_start > ROBOT_BYPASS_PHASE_TIMEOUT_MS);

    /* Line never found: abort after the search distance */
    s = (Sim){0};
    b = started(BP_SIDE_LEFT, &s);
    while (b.phase != BP_LEG_IN) run_phase(&b, &s);
    run_phase(&b, &s);
    assert(b.phase == BP_ABORT && b.why == BP_WHY_NO_LINE);

    /* Not active: zero output */
    d = bypass_step(&b, &(BypassInput){.encoder_valid = true, .range_clear = true}, 0);
    assert(!d.left_duty && !d.right_duty);

    /* Right after the servo scan the forward range is ~2 s old (HW log,
     * obstacle #1): wait stopped for a fresh sample instead of aborting. */
    s = (Sim){0};
    b = started(BP_SIDE_LEFT, &s);
    BypassInput stale = ok_input(&s);
    stale.range_stale = true;
    stale.range_clear = false;
    for (uint32_t t = 0; t < ROBOT_BYPASS_FRESH_WAIT_MS - 10; t += 10) {
        d = tick(&b, &s, stale);
        assert(!d.left_duty && !d.right_duty && b.phase == BP_PIVOT_OUT);
    }
    d = tick(&b, &s, ok_input(&s));               /* first fresh ping */
    assert(d.left_duty < 0 && d.right_duty > 0);
    d = tick(&b, &s, stale);                      /* moving: stale = sensor lost */
    assert(b.phase == BP_ABORT && b.why == BP_WHY_RANGE_STALE);
    /* never gets a fresh sample: give up after the wait */
    s = (Sim){0};
    b = started(BP_SIDE_LEFT, &s);
    for (uint32_t t = 0; t <= ROBOT_BYPASS_FRESH_WAIT_MS; t += 10) tick(&b, &s, stale);
    assert(b.phase == BP_ABORT && b.why == BP_WHY_RANGE_STALE && s.l == 0);

    /* Start gate: GO / WAIT on temporary blockers / SKIP with a reason */
    BypassGate g;
    const uint32_t fresh = 100, old = ROBOT_BYPASS_DECISION_MAX_AGE_MS + 1;
    g = bypass_gate(BP_SIDE_LEFT, true, true, 0, fresh, true, true, false);
    assert(g.action == BP_GATE_GO);
    g = bypass_gate(0, true, true, 0, fresh, true, true, false);
    assert(g.action == BP_GATE_SKIP && g.reason == BP_SKIP_NO_SIDE);
    g = bypass_gate(BP_SIDE_RIGHT, false, true, 0, fresh, true, true, false);
    assert(g.action == BP_GATE_SKIP && g.reason == BP_SKIP_DRIVE_OFF);
    g = bypass_gate(BP_SIDE_RIGHT, true, false, 0, fresh, true, true, false);
    assert(g.action == BP_GATE_SKIP && g.reason == BP_SKIP_NOT_STARTED);
    g = bypass_gate(BP_SIDE_RIGHT, true, true, ROBOT_BYPASS_MAX_ATTEMPTS, fresh, true, true, false);
    assert(g.action == BP_GATE_SKIP && g.reason == BP_SKIP_GAVE_UP);
    /* not yet held / encoder glitch / stop: wait while fresh... */
    g = bypass_gate(BP_SIDE_LEFT, true, true, 0, fresh, false, true, false);
    assert(g.action == BP_GATE_WAIT && g.reason == BP_SKIP_NOT_HELD);
    g = bypass_gate(BP_SIDE_LEFT, true, true, 0, fresh, true, false, false);
    assert(g.action == BP_GATE_WAIT && g.reason == BP_SKIP_ENCODER);
    g = bypass_gate(BP_SIDE_LEFT, true, true, 0, fresh, true, true, true);
    assert(g.action == BP_GATE_WAIT && g.reason == BP_SKIP_STOP);
    /* ...then drop the decision as stale, keeping the reason */
    g = bypass_gate(BP_SIDE_LEFT, true, true, 0, old, true, false, false);
    assert(g.action == BP_GATE_SKIP && g.stale && g.reason == BP_SKIP_ENCODER);
    g = bypass_gate(BP_SIDE_LEFT, true, true, 0, old, true, true, false);
    assert(g.action == BP_GATE_SKIP && g.stale);   /* never act on old geometry */
    for (unsigned i = 0; i < BP_SKIP_COUNT; ++i) assert(bypass_skip_str((uint8_t)i)[0] != '?');

    puts("Obstacle bypass tests passed (plan, phases, pause/abort on BLOCKED, settle between phases, faults, timeout, line search).");
    return 0;
}
