#ifndef TERRAIN_H
#define TERRAIN_H

#include <stdbool.h>
#include <stdint.h>

// Common millisecond clock. Mount +X forward, +Y left, +Z up; nose-up pitch is positive.
typedef struct {
    float x_g, y_g, z_g;
    uint32_t timestamp_ms;
    bool valid;
} TerrainAccel;

typedef struct {
    float distance_mm; // Cumulative signed wheel-path distance, not horizontal distance.
    float speed_mm_s;
    uint32_t timestamp_ms;
    bool moving, valid, simulated;
} MotorTelemetry;

typedef enum {
    TERRAIN_CALIBRATING, TERRAIN_LEVEL, TERRAIN_ASCENDING, TERRAIN_CREST,
    TERRAIN_DESCENDING, TERRAIN_COMPLETE, TERRAIN_INVALID
} TerrainState;

enum {
    TERRAIN_VALID = 1u << 0, TERRAIN_SIMULATED = 1u << 1, TERRAIN_HUMP_DONE = 1u << 2
};
enum {
    TERRAIN_SENSOR_FAULT = 1u << 0, TERRAIN_ODOMETRY_FAULT = 1u << 1,
    TERRAIN_TIMING_FAULT = 1u << 2, TERRAIN_MOTION_FAULT = 1u << 3,
    TERRAIN_RANGE_FAULT = 1u << 4
};

typedef struct {
    uint32_t timestamp_ms;
    int16_t pitch_cdeg; // Degrees * 100.
    uint8_t height_mm, peak_mm, max_peak_mm; // Current, current/last peak, completed maximum.
    uint8_t state, flags, faults;
} TerrainTelemetry;

// Caller-owned working memory. Only output is intended for other subsystems.
typedef struct {
    TerrainTelemetry output;
    bool calibrated, have_previous;
    uint16_t calibration_count;
    float calibration_sum, calibration_min, calibration_max;
    float baseline_rad, pitch_rad;
    float previous_distance_mm;
    uint32_t previous_ms, transition_ms;
    uint8_t pending_state;
    float height_mm, peak_mm, max_peak_mm, candidate_height_mm;
} Terrain;

void terrain_init(Terrain *terrain); // Full reset: recalibrate and clear maxima.
// Call at ~50 Hz. No hardware access. Fault recovery requires 1 s stationary/level;
// it discards the partial hump but preserves calibration and completed maximum.
void terrain_update(Terrain *terrain, const TerrainAccel *accel,
                    const MotorTelemetry *motor, uint32_t now_ms);
const char *terrain_state_name(uint8_t state);

#endif
