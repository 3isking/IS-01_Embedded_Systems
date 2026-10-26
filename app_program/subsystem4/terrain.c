#include "terrain.h"
#include <math.h>

#define RAD_PER_DEG (3.14159265f / 180.0f)
#define CALIBRATION_SAMPLES 25
#define ENTER_RAD (3.0f * RAD_PER_DEG)
#define EXIT_RAD (1.5f * RAD_PER_DEG)
#define SLOPE_DWELL_MS 100
#define LEVEL_DWELL_MS 200
#define RECOVERY_DWELL_MS 1000
#define MAX_AGE_MS 100
#define MAX_SKEW_MS 40
#define FILTER_TAU_MS 80.0f

void terrain_init(Terrain *t) {
    *t = (Terrain){0}; // CALIBRATING is state zero.
}

const char *terrain_state_name(uint8_t state) {
    static const char *names[] = {
        "CALIBRATING", "LEVEL", "ASCENDING", "CREST", "DESCENDING", "COMPLETE", "INVALID"
    };
    return state <= TERRAIN_INVALID ? names[state] : "UNKNOWN";
}

static void fail(Terrain *t, uint8_t fault) {
    t->output.flags &= ~(TERRAIN_VALID | TERRAIN_HUMP_DONE);
    t->output.faults |= fault;
    t->have_previous = false; // Never integrate across missing samples.
    t->transition_ms = 0;
    t->calibration_count = 0;
    t->calibration_sum = 0;
    if (t->calibrated) t->output.state = TERRAIN_INVALID;
}

static uint8_t height_byte(float mm) {
    return (uint8_t)lroundf(fminf(255, fmaxf(0, mm)));
}

static void publish(Terrain *t) {
    t->output.pitch_cdeg = (int16_t)lroundf(t->pitch_rad / RAD_PER_DEG * 100);
    t->output.height_mm = height_byte(t->height_mm);
    t->output.peak_mm = height_byte(t->peak_mm);
    t->output.max_peak_mm = height_byte(t->max_peak_mm);
}

// Change state only after the same candidate persists for the required time.
static bool transition(Terrain *t, uint8_t target, uint32_t dt, uint32_t dwell) {
    if (target != t->pending_state || target == t->output.state) t->transition_ms = 0;
    t->pending_state = target;
    if (target == t->output.state) return false;
    t->transition_ms += dt;
    if (t->transition_ms < dwell) return false;
    t->transition_ms = 0;
    t->output.state = target;
    return true;
}

void terrain_update(Terrain *t, const TerrainAccel *a,
                    const MotorTelemetry *m, uint32_t now) {
    t->output.timestamp_ms = now;
    t->output.flags = (t->output.flags & ~TERRAIN_SIMULATED) |
                      (m->simulated ? TERRAIN_SIMULATED : 0);
    float norm = sqrtf(a->x_g*a->x_g + a->y_g*a->y_g + a->z_g*a->z_g);
    uint32_t age_a = now - a->timestamp_ms, age_m = now - m->timestamp_ms;
    uint32_t dt = t->have_previous ? now - t->previous_ms : 0;
    float ds = t->have_previous ? m->distance_mm - t->previous_distance_mm : 0;
    uint8_t fault = 0;
    if (!a->valid || !isfinite(norm)) fault = TERRAIN_SENSOR_FAULT;
    else if (norm < 0.8f || norm > 1.2f) fault = TERRAIN_MOTION_FAULT;
    else if (!m->valid || !isfinite(m->distance_mm) || !isfinite(m->speed_mm_s))
        fault = TERRAIN_ODOMETRY_FAULT;
    else if (age_a > MAX_AGE_MS || age_m > MAX_AGE_MS ||
             (age_a > age_m ? age_a - age_m : age_m - age_a) > MAX_SKEW_MS)
        fault = TERRAIN_TIMING_FAULT;
    else if (t->have_previous && dt == 0) return;
    else if (dt > MAX_AGE_MS) fault = TERRAIN_TIMING_FAULT;
    else if (ds < -0.01f || ds > 50 || m->speed_mm_s < -2 ||
             (!m->moving && fabsf(ds) > 0.01f)) fault = TERRAIN_ODOMETRY_FAULT;
    if (fault) {
        fail(t, fault);
        return;
    }
    t->previous_ms = now;
    t->previous_distance_mm = m->distance_mm;
    t->have_previous = true;
    float pitch = atan2f(a->x_g, hypotf(a->y_g, a->z_g));
    bool still = !m->moving && fabsf(m->speed_mm_s) <= 2 && fabsf(ds) <= 0.01f;

    if (!t->calibrated) {
        t->output.faults = 0;
        if (!t->calibration_count) t->calibration_min = t->calibration_max = pitch;
        t->calibration_min = fminf(t->calibration_min, pitch);
        t->calibration_max = fmaxf(t->calibration_max, pitch);
        if (!still || t->calibration_max - t->calibration_min > 2 * RAD_PER_DEG) {
            t->calibration_count = 0;
            t->calibration_sum = 0;
        } else {
            t->calibration_sum += pitch;
            if (++t->calibration_count >= CALIBRATION_SAMPLES) {
                t->baseline_rad = t->calibration_sum / t->calibration_count;
                t->calibrated = true;
                t->output.state = TERRAIN_LEVEL;
                t->output.flags |= TERRAIN_VALID;
            }
        }
        return;
    }
    pitch -= t->baseline_rad;
    if (t->output.state == TERRAIN_INVALID) {
        t->pitch_rad = pitch;
        bool recover = still && fabsf(pitch) < EXIT_RAD;
        if (transition(t, recover ? TERRAIN_LEVEL : TERRAIN_INVALID, dt, RECOVERY_DWELL_MS)) {
            t->height_mm = t->peak_mm = t->candidate_height_mm = 0;
            t->output.faults = 0;
            t->output.flags |= TERRAIN_VALID; // Keep baseline and completed maximum.
        }
        publish(t);
        return;
    }

    float old_pitch = t->pitch_rad;
    t->pitch_rad += dt / (FILTER_TAU_MS + dt) * (pitch - t->pitch_rad);
    float dh = ds * 0.5f * (sinf(old_pitch) + sinf(t->pitch_rad));
    bool moving = m->moving && ds > 0.01f;
    bool level = fabsf(t->pitch_rad) < EXIT_RAD;
    uint8_t state = t->output.state, target = state;
    bool waiting = state == TERRAIN_LEVEL || state == TERRAIN_COMPLETE;

    if (waiting) {
        // Include early rise during debounce; smaller-than-threshold slopes are missed.
        if (t->pitch_rad <= EXIT_RAD) t->candidate_height_mm = 0;
        else if (moving) t->candidate_height_mm += dh;
        if (moving && t->pitch_rad > ENTER_RAD) target = TERRAIN_ASCENDING;
    } else {
        t->height_mm += dh;
        t->peak_mm = fmaxf(t->peak_mm, t->height_mm);
        if (moving) {
            if (state == TERRAIN_DESCENDING) {
                if (level) target = TERRAIN_COMPLETE;
            } else if (t->pitch_rad < -ENTER_RAD) target = TERRAIN_DESCENDING;
            else if (state == TERRAIN_ASCENDING && level) target = TERRAIN_CREST;
            else if (state == TERRAIN_CREST && t->pitch_rad > ENTER_RAD) target = TERRAIN_ASCENDING;
        }
    }
    if (transition(t, target, dt, target == TERRAIN_COMPLETE ? LEVEL_DWELL_MS : SLOPE_DWELL_MS)) {
        if (waiting) {
            t->height_mm = t->candidate_height_mm;
            t->peak_mm = fmaxf(0, t->height_mm);
            t->candidate_height_mm = 0;
            t->output.flags &= ~TERRAIN_HUMP_DONE;
        } else if (target == TERRAIN_COMPLETE) {
            t->output.flags |= TERRAIN_HUMP_DONE;
            t->max_peak_mm = fmaxf(t->max_peak_mm, t->peak_mm);
        }
    }
    if (t->peak_mm > 255 || fabsf(t->height_mm) > 255) fail(t, TERRAIN_RANGE_FAULT);
    publish(t);
}
