#ifndef JUNCTION_ROUTE_H
#define JUNCTION_ROUTE_H
#include "../robot_config.h"
#include "../robot_model.h"

static inline bool junction_route_active(const RobotRoute *r)
{
    return r->status.stage >= ROUTE_ENTER && r->status.stage <= ROUTE_SETTLE_EXIT;
}

/* Don't resume a partial turn, or act on a scan seen while motion was unsafe.
 * Before entry, cancellation just gives control back to the normal follower. */
static inline void junction_route_interrupt(RobotRoute *r)
{
    if (junction_route_active(r)) r->status.stage = ROUTE_ABORTED;
    else if (r->status.stage == ROUTE_WAIT) r->status = (RobotRouteStatus){0};
    r->resync = true;
}

#if ROBOT_JUNCTION_AVAILABLE || ROBOT_JUNCTION_STOP_ONLY
#include "encoder_odometry.h"

static inline void junction_start_entry(RobotRoute *r, const RobotWheels *w, uint32_t now,
                                        int32_t distance_mm)
{
    r->since = now;
    r->origin[0] = w->left;
    r->origin[1] = w->right;
    r->target[0] = encoder_distance_target_counts(distance_mm, LEFT_ENCODER_COUNTS_PER_REV);
    r->target[1] = encoder_distance_target_counts(distance_mm, RIGHT_ENCODER_COUNTS_PER_REV);
    r->status.stage = ROUTE_ENTER;
}

/* One bounded encoder step. Zero duty on both wheels means target reached,
 * unless the stage changed to ABORTED. Never drive a finished wheel farther. */
static inline RobotDecision junction_wheel_step(RobotRoute *r, const RobotWheels *w, uint32_t now)
{
    bool turning = r->status.stage == ROUTE_TURN;
    int left_dir = turning && r->status.action != ROUTE_RIGHT ? -1 : 1;
    int right_dir = turning ? -left_dir : 1;
    int64_t dl = (int32_t)((uint32_t)w->left - (uint32_t)r->origin[0]);
    int64_t dr = (int32_t)((uint32_t)w->right - (uint32_t)r->origin[1]);
    dl *= left_dir;
    dr *= right_dir;
    if (now - r->since >= (turning ? ROBOT_ROUTE_TURN_TIMEOUT_MS : ROBOT_ROUTE_ENTRY_TIMEOUT_MS) ||
        dl < -MOTOR_ENCODER_WRONG_DIRECTION_COUNTS || dr < -MOTOR_ENCODER_WRONG_DIRECTION_COUNTS) {
        junction_route_interrupt(r);
        return (RobotDecision){.mode = ROBOT_LINE_WAIT};
    }
    int duty = turning ? ROBOT_ROUTE_TURN_DUTY : ROBOT_BASE_DUTY;
    return (RobotDecision){.mode = ROBOT_JUNCTION,
        .left_duty = dl < r->target[0] ? left_dir * duty : 0,
        .right_duty = dr < r->target[1] ? right_dir * duty : 0};
}
#endif

#if ROBOT_JUNCTION_AVAILABLE

_Static_assert(ROBOT_ROUTE_ENTRY_MM > 0 && ROBOT_ROUTE_EXIT_MM >= 0 &&
    ROBOT_ROUTE_TURN_DUTY >= ROBOT_MIN_MOVING_DUTY && ROBOT_ROUTE_TURN_DUTY <= 100 &&
    ROBOT_ROUTE_SETTLE_MS > 0 && ROBOT_ROUTE_SETTLE_MS < ROBOT_ROUTE_SETTLE_MAX_MS,
    "Invalid junction motion configuration");

#if ROBOT_BARCODE_ROUTE_AVAILABLE
static inline uint8_t junction_route_action(uint8_t c)
{
    switch (c) {
#define ROBOT_BARCODE_ROUTE(ch, action) \
        _Static_assert(((ch) >= 'A' && (ch) <= 'Z') || ((ch) >= '0' && (ch) <= '9') || \
            (ch) == ' ' || (ch) == '-' || (ch) == '.' || (ch) == '$' || (ch) == '/' || \
            (ch) == '+' || (ch) == '%', "Route requires a Code 39 data character"); \
        _Static_assert(ROUTE_##action >= ROUTE_LEFT && ROUTE_##action <= ROUTE_FORWARD, \
                       "Route requires LEFT, RIGHT, AROUND or FORWARD"); \
        case ch: return ROUTE_##action;
#include "../../config/barcode_routes.def"
#undef ROBOT_BARCODE_ROUTE
    default: return ROUTE_NONE;
    }
}

#endif

static inline RobotDecision junction_route_abort(RobotRoute *r)
{
    junction_route_interrupt(r);
    return (RobotDecision){.mode = ROBOT_LINE_WAIT};
}

static inline void junction_route_settle(RobotRoute *r, uint8_t stage, uint32_t now,
                                         const RobotWheels *w)
{
    r->status.stage = stage;
    r->still_since = r->since = now;
    r->origin[0] = w->left;
    r->origin[1] = w->right;
}

static inline bool junction_route_finish(RobotControl *c, const RobotLine *line,
                                         uint32_t now, RobotDecision *out)
{
    if (line->state == ROBOT_LINE_AMBIGUOUS) {
        /* A wide/uncleared marking: don't blindly drive off the junction. */
        *out = junction_route_abort(&c->route);
        return true;
    }
    c->route.status.stage = ROUTE_DONE;
    /* Handoff to the selected branch is not an undecided approach. */
    c->junction_probe = line->error != 0;
    c->junction_probe_since = now - ROBOT_IR_JUNCTION_OBSERVE_MS;
    c->last_error = 0;
    c->turn_ticks = 0;
#if APP_IR_JUNCTION
    *out = (RobotDecision){.mode = ROBOT_JUNCTION_DONE};
    return true;
#else
    return false;
#endif
}

#if ROBOT_MANUAL_JUNCTION_AVAILABLE
/* Called even on a stopped tick: expire pending tests and report a rejection
 * unless the normal drive policy later admits this fresh, one-time request. */
static inline const JunctionRequest *junction_route_manual_input(RobotRoute *r,
                                                                 const RobotSnapshot *s,
                                                                 uint32_t now)
{
    if (r->status.stage == ROUTE_WAIT && !r->status.character &&
        (r->manual_session != s->manual_session ||
         now - r->manual_since >= ROBOT_MANUAL_ROUTE_MAX_MS)) {
        r->status = (RobotRouteStatus){0};
    }
    if (r->manual_session != s->manual_session) {
        r->manual_session = s->manual_session;
        r->manual_id = 0;
        r->manual_result = MANUAL_NO_RESULT;
    }
    const JunctionRequest *req = &s->manual_request;
    if (!req->id || !s->manual_session || req->session != s->manual_session ||
        req->action > ROUTE_FORWARD || now - req->stamp > JUNCTION_MANUAL_FRESH_MS ||
        (r->manual_id && now - r->manual_stamp <= JUNCTION_MANUAL_FRESH_MS &&
         (int32_t)(req->stamp - r->manual_stamp) <= 0)) return 0;
    r->manual_id = req->id;
    r->manual_stamp = req->stamp;
    r->manual_result = MANUAL_REJECTED;
    return req;
}
#endif

/* Called only after the follower's drive, line, range and stop gates. Returns
 * true when the manoeuvre owns the decision; false leaves ordinary following.
 * Both-black is the existing junction marker; a single-sensor edge isn't one. */
static inline bool junction_route_step(RobotControl *c, const RobotLine *line,
                                      const RobotWheels *w, const JunctionRequest *manual,
                                      uint32_t now, bool new_junction, RobotDecision *out)
{
    RobotRoute *r = &c->route;
    if (!w || !w->valid || (line->state != ROBOT_LINE_FOUND &&
                            line->state != ROBOT_LINE_AMBIGUOUS))
        junction_route_interrupt(r);
    if (r->status.stage == ROUTE_ABORTED) {
        *out = (RobotDecision){.mode = ROBOT_LINE_WAIT};
        return true;
    }
#if APP_IR_JUNCTION
    if (r->status.stage == ROUTE_DONE) {
        *out = (RobotDecision){.mode = ROBOT_JUNCTION_DONE};
        return true;
    }
    if (new_junction && !junction_route_active(r)) {
        r->status = (RobotRouteStatus){0, APP_IR_JUNCTION, ROUTE_WAIT};
        if (!w || !w->valid) {
            r->status.stage = ROUTE_ABORTED;
            *out = (RobotDecision){.mode = ROBOT_LINE_WAIT};
            return true;
        }
    }
#endif
#if ROBOT_MANUAL_JUNCTION_AVAILABLE
    if (manual && w && w->valid && line->state == ROBOT_LINE_FOUND && !c->crossing_pending &&
        !junction_route_active(r)) {
        /* Explicit operator choice replaces anything still queued, but never
         * changes the route during entry/turn. A same-tick barcode loses. */
        r->resync = false;
        r->seen_seq = line->barcode_seq;
        r->manual_since = now;
        if (manual->action) {
            r->status = (RobotRouteStatus){0, manual->action, ROUTE_WAIT};
            r->manual_result = MANUAL_QUEUED;
        } else {
            if (r->status.stage == ROUTE_WAIT) r->status = (RobotRouteStatus){0};
            r->manual_result = MANUAL_CLEARED;
        }
        return false;
    }
#else
    (void)manual;
#endif
#if ROBOT_BARCODE_ROUTE_AVAILABLE
    if (r->resync) {
        r->seen_seq = line->barcode_seq;
        r->resync = false;
    }
    if (line->barcode_seq != r->seen_seq) {
        r->seen_seq = line->barcode_seq;
        if (r->status.stage == ROUTE_IDLE || r->status.stage == ROUTE_DONE) {
            uint8_t action = junction_route_action(line->barcode_char);
            if (action != ROUTE_NONE) {
                r->status = (RobotRouteStatus){line->barcode_char, action, ROUTE_WAIT};
                return false; /* never consume a junction already under the sensors */
            }
        }
    }
#endif
    if (r->status.stage == ROUTE_WAIT && new_junction) {
        int32_t distance = ROBOT_ROUTE_ENTRY_MM;
        if (r->status.action == ROUTE_FORWARD) distance += ROBOT_ROUTE_EXIT_MM;
        junction_start_entry(r, w, now, distance);
    }
    if (!junction_route_active(r)) return false;
    *out = (RobotDecision){.mode = ROBOT_JUNCTION};
    if (r->status.stage == ROUTE_SETTLE_TURN || r->status.stage == ROUTE_SETTLE_EXIT) {
        if (w->left != r->origin[0] || w->right != r->origin[1]) {
            r->still_since = now;
            r->origin[0] = w->left;
            r->origin[1] = w->right;
        }
        if (now - r->since >= ROBOT_ROUTE_SETTLE_MAX_MS) {
            *out = junction_route_abort(r);
            return true;
        }
        if (now - r->still_since < ROBOT_ROUTE_SETTLE_MS) return true;
        if (r->status.stage == ROUTE_SETTLE_EXIT)
            return junction_route_finish(c, line, now, out);
        int32_t angle = r->status.action == ROUTE_AROUND ? 180000 : 90000;
        r->target[0] = encoder_turn_target_counts(angle, LEFT_ENCODER_COUNTS_PER_REV);
        r->target[1] = encoder_turn_target_counts(angle, RIGHT_ENCODER_COUNTS_PER_REV);
        r->status.stage = ROUTE_TURN;
        r->since = now;
    }
    bool turning = r->status.stage == ROUTE_TURN;
    *out = junction_wheel_step(r, w, now);
    if (r->status.stage == ROUTE_ABORTED || out->left_duty || out->right_duty) return true;
    if (r->status.action == ROUTE_FORWARD) return junction_route_finish(c, line, now, out);
    junction_route_settle(r, turning ? ROUTE_SETTLE_EXIT : ROUTE_SETTLE_TURN, now, w);
    return true;
}
#endif /* ROBOT_JUNCTION_AVAILABLE */
#endif
