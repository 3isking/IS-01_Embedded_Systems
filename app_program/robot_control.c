#include "robot_model.h"
#include "robot_config.h"

static RobotDecision stopped(uint8_t mode, uint8_t causes)
{
    return (RobotDecision){.mode = mode, .stop_causes = causes};
}

RobotDecision robot_control_step(RobotControl *c, const RobotSnapshot *s,
                                uint32_t now, bool enabled)
{
    c->latched |= s->stop_latched;
    if (c->latched)
        return stopped(c->obstacle && c->latched == ROBOT_FAULT_RANGE
                       ? ROBOT_OBSTACLE_HOLD : ROBOT_FAULT_STOP, c->latched);
    if (!enabled) return stopped(ROBOT_DISARMED, 0);

    bool line_fresh = now - s->line.timestamp_ms <= ROBOT_LINE_MAX_AGE_MS;
    bool range_fresh = now - s->range.timestamp_ms <= ROBOT_RANGE_MAX_AGE_MS;
    bool range_valid = range_fresh && s->range.error == 0 &&
                       s->range.distance_cm > 0 && s->range.distance_cm <= 511 &&
                       s->range.state != ROBOT_RANGE_INIT &&
                       s->range.state != ROBOT_RANGE_FAULT;
    bool line_valid = line_fresh && s->line.state == ROBOT_LINE_FOUND;

    if (!c->started) {
        /* No launch on stale data, a junction, failed calibration or a blocked
         * path. WiFi and unavailable terrain odometry do not authorize motion. */
        bool ready = line_valid && range_valid && s->range.state == ROBOT_RANGE_CLEAR &&
                     !(s->faults & (ROBOT_FAULT_MOTOR | ROBOT_FAULT_SYSTEM));
        if (!ready) c->ready_pending = false;
        else if (!c->ready_pending) {
            c->ready_pending = true;
            c->ready_since = now;
        } else if (now - c->ready_since >= ROBOT_START_DWELL_MS) c->started = true;
        if (!c->started) return stopped(ROBOT_INITIALISING, 0);
    }

    if (s->faults & (ROBOT_FAULT_MOTOR | ROBOT_FAULT_SYSTEM))
        c->latched |= s->faults & (ROBOT_FAULT_MOTOR | ROBOT_FAULT_SYSTEM);
    if (!range_valid) c->latched |= ROBOT_FAULT_RANGE;
    if (!line_fresh || s->line.state == ROBOT_LINE_INIT ||
        s->line.state == ROBOT_LINE_FAULT || s->line.state == ROBOT_LINE_AMBIGUOUS)
        c->latched |= ROBOT_FAULT_LINE;
#if ROBOT_MAX_HUMP_MM > 0
    if ((s->terrain.flags & TERRAIN_VALID) &&
        !(s->terrain.flags & TERRAIN_SIMULATED) &&
        now - s->terrain.timestamp_ms <= 100 &&
        s->terrain.height_mm >= ROBOT_MAX_HUMP_MM)
        c->latched |= ROBOT_FAULT_TERRAIN;
#endif
    if (!line_valid) {
        if (!c->lost_pending) { c->lost_pending = true; c->lost_since = now; }
        if (now - c->lost_since >= ROBOT_LINE_LOSS_MS) c->latched |= ROBOT_FAULT_LINE;
    } else c->lost_pending = false;

    if (c->latched) return stopped(ROBOT_FAULT_STOP, c->latched);
    /* No scan/planner exists yet. An obstacle requires a local reset: never
     * resume an interrupted manoeuvre or guess a bypass automatically. */
    if (s->range.state != ROBOT_RANGE_CLEAR) {
        c->obstacle = true;
        c->latched |= ROBOT_FAULT_RANGE;
        return stopped(ROBOT_OBSTACLE_HOLD, c->latched);
    }
    /* During a short line gap apply zero output, not blind forward motion. */
    if (!line_valid) return stopped(ROBOT_LINE_WAIT, 0);
    int correction = s->line.error * ROBOT_STEER_DUTY / 1000;
    if (correction > ROBOT_STEER_DUTY) correction = ROBOT_STEER_DUTY;
    if (correction < -ROBOT_STEER_DUTY) correction = -ROBOT_STEER_DUTY;
    return (RobotDecision){ROBOT_BASE_DUTY + correction,
                           ROBOT_BASE_DUTY - correction, ROBOT_FOLLOWING, 0};
}

uint8_t robot_line_classify(const uint16_t raw[3], const uint16_t white[3],
                            const uint16_t black[3], int16_t *error)
{
    int value[3], sum = 0;
    unsigned dark = 0;
    *error = 0;
    for (unsigned i = 0; i < 3; ++i) {
        int contrast = (int)black[i] - white[i];
        if (raw[i] > 4095 || white[i] > 4095 || black[i] > 4095 ||
            (contrast > -ROBOT_MIN_IR_CONTRAST && contrast < ROBOT_MIN_IR_CONTRAST))
            return ROBOT_LINE_FAULT;
        value[i] = ((int)raw[i] - white[i]) * 1000 / contrast;
        if (value[i] < 0) value[i] = 0;
        if (value[i] > 1000) value[i] = 1000;
        sum += value[i];
        if (value[i] >= 600) ++dark;
    }
    if (dark == 3 || (value[0] >= 600 && value[2] >= 600))
        return ROBOT_LINE_AMBIGUOUS; /* no agreed junction/finish grammar */
    if (sum < 350) return ROBOT_LINE_LOST;
    *error = (int16_t)((value[2] - value[0]) * 1000 / sum);
    return ROBOT_LINE_FOUND;
}
