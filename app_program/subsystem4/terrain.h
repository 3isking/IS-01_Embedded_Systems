#ifndef TERRAIN_H
#define TERRAIN_H

#include <stdbool.h>
#include <stdint.h>
#include "imu_diagnostics.h"

// Common millisecond clock. Mount +X forward, +Y left, +Z up; nose-up pitch is positive.
typedef struct {
    float x_g, y_g, z_g;
    uint32_t timestamp_ms;
    bool valid;
} TerrainAccel;

typedef enum {
    TERRAIN_CALIBRATING, TERRAIN_LEVEL, TERRAIN_ASCENDING, TERRAIN_CREST,
    TERRAIN_DESCENDING, TERRAIN_COMPLETE, TERRAIN_INVALID, TERRAIN_RAW
} TerrainState;

enum {
    TERRAIN_VALID = 1u << 0, // Height scale set AND healthy, zeroed sensor.
    TERRAIN_SIMULATED = 1u << 1, TERRAIN_HUMP_DONE = 1u << 2,
    TERRAIN_TILT_VALID = 1u << 3, // Healthy, zeroed tilt even before height calibration.
    TERRAIN_ESTIMATED = 1u << 4 // This ramp skipped brief dynamic-acceleration samples.
};
enum {
    TERRAIN_SENSOR_FAULT = 1u << 0, // Bit 1 reserved for the retired odometry fault.
    TERRAIN_TIMING_FAULT = 1u << 2,
    TERRAIN_MOTION_FAULT = 1u << 3, // IMU acceleration norm, NOT motor movement.
    TERRAIN_RANGE_FAULT = 1u << 4
};

typedef struct {
    uint32_t timestamp_ms;
    int16_t pitch_cdeg; // Level-relative degrees * 100; nose-up is positive.
    uint16_t peak_tilt_cdeg; // Current/last completed ramp's maximum tilt * 100.
    uint8_t height_mm, peak_mm, max_peak_mm; // Current, current/last peak, completed maximum.
    uint8_t state, flags, faults;
    // Fresh absolute pitch/norm are diagnostic only, also in normal mode.
    // raw_valid means a fresh finite vector, NOT a valid gravity/height estimate.
    // XYZ milligravity values are populated only in RAW capture mode.
    int16_t raw_pitch_cdeg, baseline_cdeg, accel_mg[3];
    uint16_t norm_mg, sample_gap_ms, recovery_ms;
    bool raw_valid;
    ImuDiagnostics sensor;
} TerrainTelemetry;

// Caller-owned working memory. Only output is intended for other subsystems.
typedef struct {
    TerrainTelemetry output;
    bool calibrated, have_previous;
    uint16_t calibration_count;
    float calibration_sum, calibration_min, calibration_max;
    float baseline_rad, pitch_rad;
    uint32_t previous_ms, transition_ms, motion_gap_ms;
    bool candidate_estimated;
    uint8_t pending_state;
    float height_mm, peak_mm, max_peak_mm;
    float peak_tilt_rad, candidate_tilt_rad;
} Terrain;

void terrain_init(Terrain *terrain); // Full reset: recalibrate and clear maxima.
// Call at ~50 Hz. No hardware access or wheel-distance integration.
// Startup uses the configured rest offset on the first healthy sample. With
// TERRAIN_USE_PRESET_BASELINE=0, hold level/still: 25 stable IMU samples zero it.
// Hard-fault recovery needs 1 s healthy/level at the original baseline, even
// while driving (no re-zeroing). Brief acceleration outliers pause estimation;
// affected ramp results carry TERRAIN_ESTIMATED. Hard faults discard the partial
// hump; baseline and completed maximum survive.
// Height calibration uses the rest and 10/23 mm references in terrain_config.h.
// IMU + clock ONLY: no motor command, encoder, speed or distance input.
void terrain_update(Terrain *terrain, const TerrainAccel *accel, uint32_t now_ms);
// Raw capture bypasses baseline/height calibration.
// Invalid reads explicitly clear raw_valid; numeric fields must then be ignored.
void terrain_read_raw(TerrainTelemetry *output, const TerrainAccel *accel, uint32_t now_ms);
const char *terrain_state_name(uint8_t state);

#endif
