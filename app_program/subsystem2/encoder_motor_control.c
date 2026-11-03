#include "encoder_motor_control.h"
#include "encoder_odometry.h"

_Static_assert(MOTOR_ENCODER_SYNC_GAIN_DEN > 0 && MOTOR_ENCODER_SYNC_GAIN_NUM >= 0 &&
               MOTOR_ENCODER_SYNC_MAX_TRIM >= 0 && MOTOR_ENCODER_SYNC_MAX_TRIM <= 20 &&
               MOTOR_ENCODER_SYNC_WINDOW_MS > 0 && MOTOR_ENCODER_STALL_MS > 0 &&
               MOTOR_ENCODER_PROGRESS_COUNTS > 0,
               "Invalid encoder motor feedback configuration");
static int sign(int value) { return (value > 0) - (value < 0); }
static int magnitude(int value) { return value < 0 ? -value : value; }
static int32_t difference(int32_t a, int32_t b)
{
    return (int32_t)((uint32_t)a - (uint32_t)b);
}
void encoder_motor_reset(EncoderMotorControl *c)
{
    *c = (EncoderMotorControl){0};
}
static RobotDecision fault(EncoderMotorControl *c, unsigned reason)
{
    c->fault = reason;
    return (RobotDecision){0, 0, ROBOT_FAULT_STOP, ROBOT_FAULT_MOTOR};
}
RobotDecision encoder_motor_apply(EncoderMotorControl *c, RobotDecision requested,
                                  uint32_t now, int32_t left, int32_t right, bool valid)
{
    if (!requested.left_duty && !requested.right_duty) {
        encoder_motor_reset(c);
        return requested;
    }
    if (c->fault) return fault(c, c->fault);
    if (!valid) return fault(c, EM_INVALID);
    int demand[2] = {requested.left_duty, requested.right_duty};
    int32_t counts[2] = {left, right};
    bool changed = false;
    for (unsigned i = 0; i < 2; ++i) {
        int direction = sign(demand[i]);
        changed |= demand[i] != c->previous[i];
        if (direction != c->direction[i]) {
            c->progress_count[i] = counts[i];
            c->progress_ms[i] = now;
            c->direction[i] = direction;
        } else if (direction) {
            int64_t progress = (int64_t)difference(counts[i], c->progress_count[i]) * direction;
            if (progress < -MOTOR_ENCODER_WRONG_DIRECTION_COUNTS)
                return fault(c, EM_WRONG_DIRECTION);
            if (progress >= MOTOR_ENCODER_PROGRESS_COUNTS) {
                c->progress_count[i] = counts[i];
                c->progress_ms[i] = now;
            }
            if (now - c->progress_ms[i] >= MOTOR_ENCODER_STALL_MS)
                return fault(c, EM_STALL);
        }
        c->previous[i] = demand[i];
    }
    if (!c->window_active || changed) {
        c->window_active = true;
        c->window_ms = now;
        c->window_count[0] = left; c->window_count[1] = right;
        c->correction_milli = 0; /* never carry straight trim into a steering change */
    } else if (now - c->window_ms >= MOTOR_ENCODER_SYNC_WINDOW_MS) {
        int lmag = magnitude(demand[0]), rmag = magnitude(demand[1]);
        if (MOTOR_ENCODER_SYNC_ENABLE && lmag && rmag) {
            int64_t lu = encoder_travel_um(difference(left, c->window_count[0]),
                                           LEFT_ENCODER_COUNTS_PER_REV) * sign(demand[0]);
            int64_t ru = encoder_travel_um(difference(right, c->window_count[1]),
                                           RIGHT_ENCODER_COUNTS_PER_REV) * sign(demand[1]);
            int maximum = lmag > rmag ? lmag : rmag;
            /* Compare progress in the REQUESTED ratio: curves and pivots
             * retain their intended wheel ratio, rather than being forced straight.
             * um error * gain = milli PWM points for a 1000 um/mm conversion. */
            int64_t error_um = (lu * rmag - ru * lmag) / maximum;
            int64_t correction = c->correction_milli +
                error_um * MOTOR_ENCODER_SYNC_GAIN_NUM / MOTOR_ENCODER_SYNC_GAIN_DEN;
            int limit = MOTOR_ENCODER_SYNC_MAX_TRIM * 1000;
            if (correction > limit) correction = limit;
            if (correction < -limit) correction = -limit;
            c->correction_milli = (int32_t)correction;
        } else c->correction_milli = 0;
        c->window_count[0] = left; c->window_count[1] = right;
        c->window_ms = now;
    }
    if (MOTOR_ENCODER_SYNC_ENABLE && demand[0] && demand[1]) {
        unsigned slower = c->correction_milli > 0 ? 1u : 0u;
        int boost = magnitude(c->correction_milli) / 1000;
        int output = magnitude(demand[slower]) + boost;
        if (output > 100) output = 100;
        demand[slower] = sign(demand[slower]) * output;
    }
    requested.left_duty = demand[0]; requested.right_duty = demand[1];
    return requested;
}
