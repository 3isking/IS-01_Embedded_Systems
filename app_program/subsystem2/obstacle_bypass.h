/*
 * obstacle_bypass.h
 * Drive around an obstacle on the side chosen by the subsystem 5 scan
 * (FR9 bypass, FR10 line reacquisition). Pure policy: no RTOS, hardware or
 * shared state, so it is host tested (testing/subsystem2/test_obstacle_bypass.c).
 *
 * Path for side LEFT (RIGHT is the mirror image), encoder counts only:
 *
 *        ALIGN  <- CROSS <- LEG_IN (until a line sensor sees black)
 *          |                \
 *          |          PIVOT_IN
 *          |          |
 *     line |          LEG_PASS   (past obstacle + car length)
 *          |          |
 *          |          PIVOT_PASS
 *        [obs]       /
 *          |   LEG_OUT  (lateral = shift_cm)
 *          |  /
 *        PIVOT_OUT (ANGLE toward the side)
 *
 * Line return (FR10): the IR sensors sit AHEAD of the wheel axle. When the
 * first sensor reaches the tape the axle is still beside the line, so a
 * pivot there would swing the sensors back off it (both white, which the
 * follower reads as "centred"). CROSS drives on by the sensor-to-axle
 * distance so the axle is over the line; ALIGN then pivots back toward the
 * original heading and hands over to the line follower the moment a sensor
 * reaches the tape (it steers toward that sensor, finishing the turn).
 * Max ANGLE + ALIGN_EXTRA, then hand over anyway.
 *
 * Safety (any doubt -> zero duty):
 *  - every forward leg needs fresh CLEAR range; BLOCKED pauses it (progress
 *    kept) and aborts after BP_BLOCKED_MAX_MS. Pivots turn in place, so a
 *    BLOCKED reading of the obstacle beside the car does not stop a pivot.
 *  - between phases the car waits stopped (ROBOT_BYPASS_SETTLE_MS, longer
 *    while the wheels still coast) and measures the next phase from there.
 *  - range FAULT/stale, a latched stop, invalid encoders, a wrong-direction
 *    wheel or a phase timeout abort at once. Stall is also caught by
 *    encoder_motor_apply() downstream.
 */
#ifndef OBSTACLE_BYPASS_H
#define OBSTACLE_BYPASS_H
#include <stdbool.h>
#include <stdint.h>
#include "../robot_model.h"
#include "../robot_config.h"
#include "encoder_odometry.h"

enum { BP_IDLE, BP_PIVOT_OUT, BP_LEG_OUT, BP_PIVOT_PASS, BP_LEG_PASS,
       BP_PIVOT_IN, BP_LEG_IN, BP_CROSS, BP_ALIGN, BP_DONE, BP_ABORT,
       /* report-only codes (never stored in ObstacleBypass.phase): */
       BP_REPORT_OFF_LINE, BP_REPORT_LINE_BACK };
enum { BP_OK, BP_WHY_RANGE_FAULT, BP_WHY_BLOCKED, BP_WHY_STOP, BP_WHY_ENCODER,
       BP_WHY_TIMEOUT, BP_WHY_WRONG_DIRECTION, BP_WHY_NO_LINE, BP_WHY_BAD_PLAN,
       BP_WHY_RANGE_STALE };
enum { BP_SIDE_LEFT = 1, BP_SIDE_RIGHT = 2 }; /* same values as S5_SIDE_xxx */

typedef struct {
    uint8_t phase, why, side;
    bool paused;
    bool moved;            /* any wheel commanded since the start */
    uint8_t align_stage;   /* ALIGN: 0 wait white, 1 wait black -> done */
    bool settling;         /* stopped between phases until the wheels are still */
    uint32_t phase_since, paused_since, settle_since;
    int32_t origin[2];
    int32_t out_mm, pass_mm; /* planned leg lengths */
} ObstacleBypass;

typedef struct {
    int32_t left, right;   /* encoder counts, positive = vehicle forward */
    bool encoder_valid;
    bool range_clear;      /* fresh CLEAR forward range */
    bool range_fault;      /* FAULT, error or INIT range data */
    bool range_stale;      /* no fresh range sample (older than ROBOT_RANGE_MAX_AGE_MS) */
    bool line_seen;        /* a steering sensor on black (FOUND+error / AMBIGUOUS) */
    bool stop_requested;   /* any latched stop */
} BypassInput;

/* sin/cos(angle) * 1000 for the supported pivot angles */
static inline int32_t bypass_sin1000(int32_t mdeg)
{
    return mdeg >= 60000 ? 866 : mdeg >= 45000 ? 707 : 500; /* 60/45/30 deg */
}
static inline int32_t bypass_cos1000(int32_t mdeg)
{
    return mdeg >= 60000 ? 500 : mdeg >= 45000 ? 707 : 866;
}
_Static_assert(ROBOT_BYPASS_ANGLE_MDEG == 30000 || ROBOT_BYPASS_ANGLE_MDEG == 45000 ||
               ROBOT_BYPASS_ANGLE_MDEG == 60000, "Bypass angle must be 30, 45 or 60 deg");

/* Plan the legs from the scan decision. shift_cm = sideways move of the car
 * centre (already includes half the car + FR9 clearance); closest/width from
 * the scan. Returns false (stay stopped) for an unusable plan. */
static inline bool bypass_start(ObstacleBypass *b, uint8_t side, uint16_t shift_cm,
                                uint16_t closest_cm, uint16_t width_cm,
                                uint32_t now, int32_t left, int32_t right)
{
    *b = (ObstacleBypass){0};
    if (side != BP_SIDE_LEFT && side != BP_SIDE_RIGHT) {
        b->phase = BP_ABORT; b->why = BP_WHY_BAD_PLAN;
        return false;
    }
    /* Never refuse over the size of the move: clamp it. A short move is
     * caught by the guarded pass leg (BLOCKED -> pause/abort -> rescan). */
    if (shift_cm < ROBOT_BYPASS_MIN_SHIFT_CM) shift_cm = ROBOT_BYPASS_MIN_SHIFT_CM;
    if (shift_cm > ROBOT_BYPASS_MAX_SHIFT_CM) shift_cm = ROBOT_BYPASS_MAX_SHIFT_CM;
    int32_t s = bypass_sin1000(ROBOT_BYPASS_ANGLE_MDEG);
    int32_t c = bypass_cos1000(ROBOT_BYPASS_ANGLE_MDEG);
    b->side = side;
    b->out_mm = ((int32_t)shift_cm * 10 * 1000 + s - 1) / s;
    /* Forward travel until the wheel AXLE (the pivot point) is past the
     * obstacle's far side: sensor->front + depth (~width, round objects) +
     * sensor-to-axle + margin, minus what LEG_OUT already covered forward.
     * The rear need not clear first: PIVOT_IN swings the rear AWAY from
     * the obstacle (the car turns toward the line on the obstacle side). */
    int32_t depth = width_cm ? width_cm : ROBOT_BYPASS_DEFAULT_DEPTH_CM;
    int32_t pass = ((int32_t)closest_cm + depth) * 10 + ROBOT_BYPASS_US_TO_AXLE_MM +
                   ROBOT_BYPASS_MARGIN_MM - b->out_mm * c / 1000;
    b->pass_mm = pass < ROBOT_BYPASS_MIN_PASS_MM ? ROBOT_BYPASS_MIN_PASS_MM : pass;
    b->phase = BP_PIVOT_OUT; b->phase_since = now;
    b->origin[0] = left; b->origin[1] = right;
    return true;
}

static inline bool bypass_active(const ObstacleBypass *b)
{
    return b->phase != BP_IDLE && b->phase != BP_DONE && b->phase != BP_ABORT;
}
static inline bool bypass_pivoting(const ObstacleBypass *b)
{
    return b->phase == BP_PIVOT_OUT || b->phase == BP_PIVOT_PASS ||
           b->phase == BP_PIVOT_IN || b->phase == BP_ALIGN;
}

/* +1 = counterclockwise (left) pivot, -1 = clockwise */
static inline int bypass_turn_dir(const ObstacleBypass *b)
{
    int toward = b->side == BP_SIDE_LEFT ? 1 : -1;
    return (b->phase == BP_PIVOT_OUT || b->phase == BP_ALIGN) ? toward : -toward;
}

static inline RobotDecision bypass_zero(uint8_t mode, uint8_t causes)
{
    return (RobotDecision){0, 0, mode, causes};
}
static inline RobotDecision bypass_abort(ObstacleBypass *b, uint8_t why)
{
    b->phase = BP_ABORT; b->why = why; b->paused = false;
    return bypass_zero(ROBOT_OBSTACLE_HOLD, 0);
}
static inline void bypass_next(ObstacleBypass *b, uint8_t phase, uint32_t now,
                               const BypassInput *in)
{
    b->phase = phase; b->phase_since = now; b->paused = false;
    b->align_stage = 0;
    b->origin[0] = in->left; b->origin[1] = in->right;
    /* The wheels are still turning the old way: wait before the new phase. */
    b->settling = true; b->settle_since = now;
}

static inline RobotDecision bypass_step(ObstacleBypass *b, const BypassInput *in,
                                        uint32_t now)
{
    if (!bypass_active(b)) return bypass_zero(ROBOT_OBSTACLE_HOLD, 0);
    if (in->stop_requested) return bypass_abort(b, BP_WHY_STOP);
    if (!in->encoder_valid) return bypass_abort(b, BP_WHY_ENCODER);
    if (in->range_fault) return bypass_abort(b, BP_WHY_RANGE_FAULT);
    if (in->range_stale) {
        /* The servo scan just ran: forward pings were paused for ~2 s, so
         * the first ticks see old data. Wait, stopped, for the first fresh
         * sample. Once the wheels have moved, stale data means the sensor
         * stopped reporting: abort. */
        if (!b->moved && now - b->phase_since < ROBOT_BYPASS_FRESH_WAIT_MS)
            return bypass_zero(ROBOT_BYPASSING, 0);
        return bypass_abort(b, BP_WHY_RANGE_STALE);
    }
    if (!b->moved) b->phase_since = now; /* the wait does not eat the pivot timeout */
    if (b->settling) {
        /* Zero duty until the minimum pause has passed AND the counts have
         * stopped changing (or the maximum is reached). The phase is then
         * measured from where the car actually stopped, so coasting is
         * neither a "wrong direction" nor part of the next leg/pivot. */
        bool still = in->left == b->origin[0] && in->right == b->origin[1];
        uint32_t waited = now - b->settle_since;
        b->origin[0] = in->left; b->origin[1] = in->right;
        if (waited < ROBOT_BYPASS_SETTLE_MS ||
            (!still && waited < ROBOT_BYPASS_SETTLE_MAX_MS))
            return bypass_zero(ROBOT_BYPASSING, 0);
        b->settling = false;
        b->phase_since = now; /* the pause does not eat the phase timeout */
    }

    bool pivot = bypass_pivoting(b);
    int32_t now_counts[2] = {in->left, in->right};
    int dir[2] = {1, 1};
    if (pivot) {
        int t = bypass_turn_dir(b);
        dir[0] = -t; dir[1] = t;   /* left pivot: left back, right forward */
    }

    /* Forward legs: obstacle protection. Pause on BLOCKED, keep progress. */
    if (!pivot && !in->range_clear) {
        if (!b->paused) { b->paused = true; b->paused_since = now; }
        if (now - b->paused_since >= ROBOT_BYPASS_BLOCKED_MAX_MS)
            return bypass_abort(b, BP_WHY_BLOCKED);
        return bypass_zero(ROBOT_BYPASSING, 0);
    }
    if (b->paused) {
        /* Paused time does not count against the motion timeout. */
        b->phase_since += now - b->paused_since;
        b->paused = false;
    }
    int32_t mm = b->phase == BP_LEG_OUT  ? b->out_mm :
                 b->phase == BP_LEG_PASS ? b->pass_mm :
                 b->phase == BP_LEG_IN   ? b->out_mm + ROBOT_BYPASS_SEARCH_MM :
                 b->phase == BP_CROSS    ? ROBOT_BYPASS_SENSOR_TO_AXLE_MM : 0;
    /* A fixed limit aborted long legs on a slow robot (then the follower
     * drove off straight). Legs get base + length at the minimum speed;
     * a wheel that is not turning is caught by the encoder stall check. */
    uint32_t limit = ROBOT_BYPASS_PHASE_TIMEOUT_MS;
    if (!pivot) limit += (uint32_t)mm * 1000u / ROBOT_BYPASS_MIN_SPEED_MM_S;
    if (now - b->phase_since >= limit)
        return bypass_abort(b, BP_WHY_TIMEOUT);

    uint32_t target[2];
    for (unsigned i = 0; i < 2; ++i) {
        uint32_t cpr = i ? RIGHT_ENCODER_COUNTS_PER_REV : LEFT_ENCODER_COUNTS_PER_REV;
        /* ALIGN is stopped by the line sensors; the angle is only a limit. */
        int32_t mdeg = (b->phase == BP_ALIGN && !ROBOT_STRAIGHT_TEST)
                       ? ROBOT_BYPASS_ANGLE_MDEG + ROBOT_BYPASS_ALIGN_EXTRA_MDEG
                       : ROBOT_BYPASS_ANGLE_MDEG;
        target[i] = (uint32_t)(pivot ? encoder_turn_target_counts(mdeg, cpr)
                                     : encoder_distance_target_counts(mm, cpr));
    }

    if (b->phase == BP_LEG_IN && in->line_seen) {
        bypass_next(b, BP_CROSS, now, in);   /* bring the axle over the line */
        b->settling = false; /* same direction: measure from the detection point */
        return bypass_zero(ROBOT_BYPASSING, 0);
    }
    if (b->phase == BP_ALIGN && !ROBOT_STRAIGHT_TEST) {
        /* Ignore black at the start (still on the tape), then hand over as
         * soon as a sensor reaches the tape: the follower steers toward the
         * black sensor, which continues this same turn onto the line. */
        if (b->align_stage == 0 && !in->line_seen) b->align_stage = 1;
        else if (b->align_stage == 1 && in->line_seen) {
            b->phase = BP_DONE;
            return bypass_zero(ROBOT_BYPASSING, 0);
        }
    }

    int duty[2] = {0, 0};
    bool complete = true;
    for (unsigned i = 0; i < 2; ++i) {
        int32_t delta = (int32_t)((uint32_t)now_counts[i] - (uint32_t)b->origin[i]);
        int64_t progress = (int64_t)delta * dir[i];
        if (progress < -MOTOR_ENCODER_WRONG_DIRECTION_COUNTS)
            return bypass_abort(b, BP_WHY_WRONG_DIRECTION);
        if (progress >= (int64_t)target[i]) continue; /* each wheel stops on its own */
        complete = false;
        duty[i] = dir[i] * (pivot ? ROBOT_BYPASS_PIVOT_DUTY : ROBOT_BYPASS_DUTY);
        b->moved = true;
    }
    if (complete) {
        switch (b->phase) {
        case BP_PIVOT_OUT:  bypass_next(b, BP_LEG_OUT, now, in); break;
        case BP_LEG_OUT:    bypass_next(b, BP_PIVOT_PASS, now, in); break;
        case BP_PIVOT_PASS: bypass_next(b, BP_LEG_PASS, now, in); break;
        case BP_LEG_PASS:   bypass_next(b, BP_PIVOT_IN, now, in); break;
        case BP_PIVOT_IN:   bypass_next(b, BP_LEG_IN, now, in); break;
        case BP_LEG_IN:
            /* Searched the whole leg without finding the line. */
            if (ROBOT_STRAIGHT_TEST) bypass_next(b, BP_CROSS, now, in);
            else return bypass_abort(b, BP_WHY_NO_LINE);
            break;
        case BP_CROSS:      bypass_next(b, BP_ALIGN, now, in); break;
        case BP_ALIGN:      b->phase = BP_DONE; break; /* limit: hand over anyway */
        default:            break;
        }
        return bypass_zero(ROBOT_BYPASSING, 0); /* one stopped tick per phase change */
    }
    return (RobotDecision){(int8_t)duty[0], (int8_t)duty[1], ROBOT_BYPASSING, 0};
}

/* Should a new scan decision start a bypass?  GO, WAIT (a temporary
 * blocker; try again next tick while the decision is fresh) or SKIP (drop
 * this decision; reason says why, for the serial log). */
enum { BP_GATE_GO, BP_GATE_WAIT, BP_GATE_SKIP };
enum { BP_SKIP_NONE, BP_SKIP_NO_SIDE, BP_SKIP_DRIVE_OFF, BP_SKIP_NOT_STARTED,
       BP_SKIP_GAVE_UP, BP_SKIP_NOT_HELD, BP_SKIP_ENCODER, BP_SKIP_STOP, BP_SKIP_COUNT };
typedef struct { uint8_t action, reason; bool stale; } BypassGate;

static inline BypassGate bypass_gate(uint8_t side, bool drive, bool started,
                                     unsigned failures, uint32_t age_ms, bool held,
                                     bool encoder_valid, bool stop_latched)
{
    BypassGate g = {BP_GATE_SKIP, BP_SKIP_NONE, false};
    /* Permanent for this decision */
    if (side != BP_SIDE_LEFT && side != BP_SIDE_RIGHT) g.reason = BP_SKIP_NO_SIDE;
    else if (!drive) g.reason = BP_SKIP_DRIVE_OFF;
    else if (!started) g.reason = BP_SKIP_NOT_STARTED;
    else if (failures >= ROBOT_BYPASS_MAX_ATTEMPTS) g.reason = BP_SKIP_GAVE_UP;
    if (g.reason) return g;
    /* Temporary: wait while the decision is fresh, then give up on it */
    g.reason = !held ? BP_SKIP_NOT_HELD : !encoder_valid ? BP_SKIP_ENCODER :
               stop_latched ? BP_SKIP_STOP : BP_SKIP_NONE;
    if (!g.reason) {
        if (age_ms <= ROBOT_BYPASS_DECISION_MAX_AGE_MS) { g.action = BP_GATE_GO; return g; }
        g.reason = BP_SKIP_NOT_HELD; /* fresh-data window missed */
    }
    if (age_ms <= ROBOT_BYPASS_DECISION_MAX_AGE_MS) g.action = BP_GATE_WAIT;
    else g.stale = true;
    return g;
}

static inline const char *bypass_skip_str(uint8_t reason)
{
    static const char *const s[BP_SKIP_COUNT] = {"-", "decision is stay",
        "drive disabled", "robot not started", "3 failed bypasses in a row",
        "robot not in OBSTACLE_HOLD", "encoders invalid", "stop latched"};
    return reason < BP_SKIP_COUNT ? s[reason] : "?";
}

static inline const char *bypass_phase_str(uint8_t phase)
{
    static const char *const s[] = {"idle", "pivot out", "leg out", "pivot parallel",
        "pass", "pivot in", "leg in (line search)", "cross line", "align on line", "done", "abort",
        "stopped OFF the line -- waiting for a line sensor to see the tape",
        "tape seen again -- line following resumes"};
    return phase < sizeof s / sizeof s[0] ? s[phase] : "?";
}
static inline const char *bypass_why_str(uint8_t why)
{
    static const char *const s[] = {"ok", "range fault", "blocked too long",
        "stop requested", "encoder invalid", "phase timeout", "wheel wrong direction",
        "line not found", "bad plan", "range data stale"};
    return why < sizeof s / sizeof s[0] ? s[why] : "?";
}
#endif
