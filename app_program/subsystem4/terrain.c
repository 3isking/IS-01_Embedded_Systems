#include "terrain.h"
#include "terrain_config.h"
#include <math.h>

#define RAD_PER_DEG (3.14159265f / 180.0f)
#define CALIBRATION_SAMPLES 25
#define ENTER_RAD (TERRAIN_ENTER_DEG * RAD_PER_DEG)
#define EXIT_RAD (TERRAIN_EXIT_DEG * RAD_PER_DEG)
#define FALL_RAD (TERRAIN_FALL_DEG * RAD_PER_DEG)
#define SLOPE_DWELL_MS 100
#define LEVEL_DWELL_MS 200
#define RECOVERY_DWELL_MS 1000
#define MAX_AGE_MS 100
#define FILTER_TAU_MS 80.0f

void terrain_init(Terrain *t) {
    *t = (Terrain){0};
}

const char *terrain_state_name(uint8_t state) {
    static const char *names[] = {
        "CALIBRATING", "LEVEL", "ASCENDING", "CREST", "DESCENDING", "COMPLETE", "INVALID", "RAW"
    };
    return state <= TERRAIN_RAW ? names[state] : "UNKNOWN";
}

void terrain_read_raw(TerrainTelemetry *out, const TerrainAccel *a, uint32_t now) {
    *out = (TerrainTelemetry){.timestamp_ms = now, .state = TERRAIN_RAW};
    float norm = sqrtf(a->x_g*a->x_g + a->y_g*a->y_g + a->z_g*a->z_g);
    if (!a->valid || !isfinite(norm)) {
        out->faults = TERRAIN_SENSOR_FAULT;
        return;
    }
    if (now - a->timestamp_ms > MAX_AGE_MS) {
        out->faults = TERRAIN_TIMING_FAULT;
        return;
    }
    const float xyz[] = {a->x_g, a->y_g, a->z_g};
    for (unsigned i = 0; i < 3; ++i)
        out->accel_mg[i] = (int16_t)lroundf(fmaxf(-32768, fminf(32767, xyz[i] * 1000)));
    out->norm_mg = (uint16_t)lroundf(fminf(65535, norm * 1000));
    out->raw_pitch_cdeg = (int16_t)lroundf(
        atan2f(a->x_g, hypotf(a->y_g, a->z_g)) / RAD_PER_DEG * 100);
    out->raw_valid = true;
    // Report out-of-range acceleration, but still expose it for diagnosis.
    if (norm < 0.8f || norm > 1.2f) out->faults = TERRAIN_MOTION_FAULT;
    // Never set TERRAIN_VALID/TERRAIN_TILT_VALID: RAW is not zeroed or scaled.
}

static void clear_partial(Terrain *t) {
    t->height_mm = t->peak_mm = 0;
    t->peak_tilt_rad = t->candidate_tilt_rad = 0;
    t->candidate_estimated = false;
    t->motion_gap_ms = 0;
    t->output.flags &= ~TERRAIN_ESTIMATED;
}

static void fail(Terrain *t, uint8_t fault) {
    t->output.flags &= ~(TERRAIN_VALID | TERRAIN_TILT_VALID | TERRAIN_HUMP_DONE);
    t->output.faults |= fault;
    t->have_previous = false;
    t->transition_ms = 0;
    t->calibration_count = 0;
    t->calibration_sum = 0;
    clear_partial(t); // Discard interrupted runs, not the completed maximum.
    if (t->calibrated) t->output.state = TERRAIN_INVALID;
}

static uint8_t height_byte(float mm) {
    return (uint8_t)lroundf(fminf(255, fmaxf(0, mm)));
}

static void publish(Terrain *t) {
    t->output.baseline_cdeg = t->calibrated ? (int16_t)lroundf(t->baseline_rad / RAD_PER_DEG * 100) :
        (TERRAIN_USE_PRESET_BASELINE ? TERRAIN_REST_PITCH_CDEG : 0);
    t->output.recovery_ms = t->output.state == TERRAIN_INVALID ? (uint16_t)t->transition_ms : 0;
    t->output.pitch_cdeg = (int16_t)lroundf(t->pitch_rad / RAD_PER_DEG * 100);
    t->output.peak_tilt_cdeg = (uint16_t)lroundf(t->peak_tilt_rad / RAD_PER_DEG * 100);
    t->output.height_mm = height_byte(t->height_mm);
    t->output.peak_mm = height_byte(t->peak_mm);
    t->output.max_peak_mm = height_byte(t->max_peak_mm);
}

static void mark_valid(Terrain *t) {
    t->output.flags |= TERRAIN_TILT_VALID;
    if (TERRAIN_CALIBRATION_TILT_CDEG > 0) t->output.flags |= TERRAIN_VALID;
}

/* A rigid wheel-to-ball pivot suggests height proportional to sin(tilt).
 * The two measured ramps do not share one proportionality constant, so use
 * a continuous empirical interpolation through both measured sine/height
 * pairs and zero. Above the second ramp, extrapolate the final segment. */
static float tilt_height(float tilt) {
    if (TERRAIN_CALIBRATION_TILT_CDEG == 0) return 0;
    float x = sinf(fmaxf(0, tilt));
    float first = sinf(TERRAIN_CALIBRATION_TILT_CDEG * 0.01f * RAD_PER_DEG);
    if (TERRAIN_SECOND_CALIBRATION_TILT_CDEG == 0 || x <= first)
        return 10.0f * x / first;
    float second = sinf(TERRAIN_SECOND_CALIBRATION_TILT_CDEG * 0.01f * RAD_PER_DEG);
    return 10.0f + (TERRAIN_SECOND_HEIGHT_MM - 10.0f) * (x - first) / (second - first);
}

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

void terrain_update(Terrain *t, const TerrainAccel *a, uint32_t now) {
    t->output.timestamp_ms = now;
    float norm = sqrtf(a->x_g*a->x_g + a->y_g*a->y_g + a->z_g*a->z_g);
    uint32_t dt = t->have_previous ? now - t->previous_ms : 0;
    t->output.sample_gap_ms = (uint16_t)(dt > 65535u ? 65535u : dt);
    t->output.norm_mg = isfinite(norm) ? (uint16_t)lroundf(fminf(65535, norm * 1000)) : 0;
    t->output.raw_valid = a->valid && isfinite(norm) && now - a->timestamp_ms <= MAX_AGE_MS;
    float pitch = t->output.raw_valid ? atan2f(a->x_g, hypotf(a->y_g, a->z_g)) : 0;
    t->output.raw_pitch_cdeg = t->output.raw_valid ? (int16_t)lroundf(pitch / RAD_PER_DEG * 100) : 0;
    uint8_t fault = 0;
    if (!a->valid || !isfinite(norm)) fault = TERRAIN_SENSOR_FAULT;
    else if (now - a->timestamp_ms > MAX_AGE_MS || dt > MAX_AGE_MS)
        fault = TERRAIN_TIMING_FAULT;
    else if (norm < 0.8f || norm > 1.2f) {
        /* Never convert a dynamic acceleration vector into a false peak.
         * A bounded gap can preserve an in-progress ramp, but no transitions
         * or height validity may advance on these rejected samples. */
        if (t->calibrated && t->output.state != TERRAIN_INVALID &&
            t->motion_gap_ms + dt <= TERRAIN_MOTION_GRACE_MS) {
            t->motion_gap_ms += dt;
            t->previous_ms = now;
            t->have_previous = true;
            t->transition_ms = 0;
            t->output.flags &= ~(TERRAIN_VALID | TERRAIN_TILT_VALID);
            t->output.faults = TERRAIN_MOTION_FAULT;
            if (t->output.state == TERRAIN_LEVEL || t->output.state == TERRAIN_COMPLETE)
                t->candidate_estimated = true;
            else t->output.flags |= TERRAIN_ESTIMATED;
            publish(t);
            return;
        }
        fault = TERRAIN_MOTION_FAULT;
    } else if (t->motion_gap_ms && t->motion_gap_ms + dt > TERRAIN_MOTION_GRACE_MS)
        fault = TERRAIN_MOTION_FAULT;
    if (fault) {
        fail(t, fault);
        publish(t);
        return;
    }
    if (t->have_previous && dt == 0) return;
    t->previous_ms = now;
    t->have_previous = true;
    t->motion_gap_ms = 0;
    if (!t->calibrated && TERRAIN_USE_PRESET_BASELINE) {
        t->baseline_rad = TERRAIN_REST_PITCH_CDEG * 0.01f * RAD_PER_DEG;
        t->pitch_rad = pitch - t->baseline_rad;
        t->calibrated = true;
        t->output.state = TERRAIN_LEVEL;
        t->output.faults = 0;
        mark_valid(t); // Only reached after a healthy, fresh acceleration read.
    }
    if (!t->calibrated) {
        t->output.faults = 0;
        if (!t->calibration_count) t->calibration_min = t->calibration_max = pitch;
        t->calibration_min = fminf(t->calibration_min, pitch);
        t->calibration_max = fmaxf(t->calibration_max, pitch);
        // Optional zeroing uses only IMU stability, never motor/encoder status.
        // The caller must physically hold level/still in this non-preset mode.
        if (t->calibration_max - t->calibration_min > 2 * RAD_PER_DEG) {
            t->calibration_count = 0;
            t->calibration_sum = 0;
        } else {
            t->calibration_sum += pitch;
            if (++t->calibration_count >= CALIBRATION_SAMPLES) {
                t->baseline_rad = t->calibration_sum / t->calibration_count;
                t->calibrated = true;
                t->output.state = TERRAIN_LEVEL;
                mark_valid(t);
            }
        }
        publish(t);
        return;
    }
    pitch -= t->baseline_rad;
    if (t->output.state == TERRAIN_INVALID) {
        t->pitch_rad = pitch;
        bool recover = fabsf(pitch) < EXIT_RAD; // Healthy/level for 1 s, even while driving.
        if (transition(t, recover ? TERRAIN_LEVEL : TERRAIN_INVALID, dt, RECOVERY_DWELL_MS)) {
            clear_partial(t);
            t->output.faults = 0;
            mark_valid(t);
        }
        publish(t);
        return;
    }

    t->output.faults = 0;
    mark_valid(t); // Restore validity after a brief rejected acceleration burst.
    float old_pitch = t->pitch_rad;
    t->pitch_rad += dt / (FILTER_TAU_MS + dt) * (pitch - t->pitch_rad);
    bool level = fabsf(t->pitch_rad) < EXIT_RAD;
    uint8_t state = t->output.state, target = state;
    bool waiting = state == TERRAIN_LEVEL || state == TERRAIN_COMPLETE;

    if (waiting) {
        if (t->pitch_rad <= EXIT_RAD) {
            t->candidate_tilt_rad = 0;
            t->candidate_estimated = false;
        } else t->candidate_tilt_rad = fmaxf(t->candidate_tilt_rad, t->pitch_rad);
        if (t->pitch_rad > ENTER_RAD) target = TERRAIN_ASCENDING;
    } else {
        t->peak_tilt_rad = fmaxf(t->peak_tilt_rad, t->pitch_rad);
        t->height_mm = tilt_height(t->pitch_rad);
        t->peak_mm = tilt_height(t->peak_tilt_rad);
        /* Returning to level completes a run even if pitch never goes negative.
         * DESCENDING means the front ball is lowering, not nose-down attitude. */
        if (level) target = TERRAIN_COMPLETE;
        else if (t->peak_tilt_rad - t->pitch_rad > FALL_RAD) target = TERRAIN_DESCENDING;
        else if (t->pitch_rad - old_pitch > 0.5f * RAD_PER_DEG * dt / 1000.0f)
            target = TERRAIN_ASCENDING;
        else target = TERRAIN_CREST;
    }
    if (transition(t, target, dt, target == TERRAIN_COMPLETE ? LEVEL_DWELL_MS : SLOPE_DWELL_MS)) {
        if (waiting) {
            t->peak_tilt_rad = t->candidate_tilt_rad;
            t->height_mm = tilt_height(t->pitch_rad);
            t->peak_mm = tilt_height(t->peak_tilt_rad);
            t->candidate_tilt_rad = 0;
            t->output.flags &= ~(TERRAIN_HUMP_DONE | TERRAIN_ESTIMATED);
            if (t->candidate_estimated) t->output.flags |= TERRAIN_ESTIMATED;
            t->candidate_estimated = false;
        } else if (target == TERRAIN_COMPLETE) {
            t->height_mm = 0;
            t->output.flags |= TERRAIN_HUMP_DONE;
            t->max_peak_mm = fmaxf(t->max_peak_mm, t->peak_mm);
        }
    }
    if (t->peak_mm > 255 || t->pitch_rad > 90 * RAD_PER_DEG)
        fail(t, TERRAIN_RANGE_FAULT);
    publish(t);
}
