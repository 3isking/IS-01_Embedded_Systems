// IMU-only algorithm regressions: bash tools/test_terrain.sh
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "terrain.h"
#include "terrain_config.h"

#define RAD_PER_DEG (3.14159265f / 180.0f)
static uint32_t clock_ms;

static void step_scaled(Terrain *t, float pitch_deg, float g) {
    clock_ms += 20;
    float pitch = pitch_deg * RAD_PER_DEG;
    TerrainAccel a = {g * sinf(pitch), 0, g * cosf(pitch), clock_ms, true};
    terrain_update(t, &a, clock_ms);
}
static void step(Terrain *t, float pitch) { step_scaled(t, pitch, 1); }
static void repeat(Terrain *t, unsigned n, float pitch) {
    for (unsigned i = 0; i < n; ++i) step(t, pitch);
}
static void check_valid(const Terrain *t) {
    assert(t->output.flags & TERRAIN_TILT_VALID);
    assert(!!(t->output.flags & TERRAIN_VALID) == (TERRAIN_CALIBRATION_TILT_CDEG > 0));
    assert(t->output.faults == 0);
}
static void calibrated(Terrain *t) {
    clock_ms = 0;
    terrain_init(t);
    repeat(t, 24, 0);
    assert(!t->calibrated);
    step(t, 0);
    assert(t->calibrated && t->output.state == TERRAIN_LEVEL);
    check_valid(t);
}
static float expected_height(float deg) {
    if (TERRAIN_CALIBRATION_TILT_CDEG == 0) return 0;
    return 10 * sinf(deg * RAD_PER_DEG) /
           sinf(TERRAIN_CALIBRATION_TILT_CDEG * 0.01f * RAD_PER_DEG);
}
static void completed(Terrain *t, float peak) {
    repeat(t, 100, peak);
    repeat(t, 100, 0);
    assert(t->output.state == TERRAIN_COMPLETE);
    assert(t->output.flags & TERRAIN_HUMP_DONE);
}
static void test_raw_capture(void) {
    TerrainTelemetry out;
    TerrainAccel a = {0, 0, 1, 1000, true};
    terrain_read_raw(&out, &a, 1000);
    assert(out.state == TERRAIN_RAW && out.raw_valid && out.faults == 0);
    assert(out.raw_pitch_cdeg == 0 && out.accel_mg[0] == 0);
    assert(out.accel_mg[2] == 1000 && out.norm_mg == 1000);
    assert(out.flags == 0 && out.height_mm == 0);
    a.x_g = sinf(5 * RAD_PER_DEG);
    a.z_g = cosf(5 * RAD_PER_DEG);
    terrain_read_raw(&out, &a, 1000);
    assert(out.raw_valid && out.raw_pitch_cdeg == 500);
    assert(out.accel_mg[0] == 87 && out.accel_mg[2] == 996);
    a.x_g = -a.x_g;
    terrain_read_raw(&out, &a, 1000);
    assert(out.raw_pitch_cdeg == -500 && out.accel_mg[0] == -87);
    a = (TerrainAccel){0, 0, 1.5f, 1000, true};
    terrain_read_raw(&out, &a, 1000);
    assert(out.raw_valid && out.norm_mg == 1500 && out.faults == TERRAIN_MOTION_FAULT);
    a.valid = false;
    terrain_read_raw(&out, &a, 1000);
    assert(!out.raw_valid && out.faults == TERRAIN_SENSOR_FAULT && out.accel_mg[2] == 0);
    a.valid = true;
    terrain_read_raw(&out, &a, 1101);
    assert(!out.raw_valid && out.faults == TERRAIN_TIMING_FAULT);
    a.x_g = NAN;
    terrain_read_raw(&out, &a, 1000);
    assert(!out.raw_valid && out.faults == TERRAIN_SENSOR_FAULT);
}

int main(void) {
    test_raw_capture();
    Terrain t;
    calibrated(&t);
    repeat(&t, 100, 0);
    repeat(&t, 100, 0.2f);
    assert(t.output.state == TERRAIN_LEVEL && t.output.peak_tilt_cdeg == 0);

    // Positive rise/hold/fall/level, with no movement metadata at any stage.
    calibrated(&t);
    for (unsigned i = 1; i <= 100; ++i) step(&t, i * 0.1f);
    assert(t.output.state == TERRAIN_ASCENDING);
    repeat(&t, 100, 10);
    assert(t.output.state == TERRAIN_CREST);
    assert(t.output.peak_tilt_cdeg >= 999 && t.output.peak_tilt_cdeg <= 1001);
    assert(fabsf(t.peak_mm - expected_height(10)) < 0.1f);
    assert(!(t.output.flags & TERRAIN_HUMP_DONE));
    repeat(&t, 100, 5);
    assert(t.output.state == TERRAIN_DESCENDING && t.output.pitch_cdeg > 490);
    assert(fabsf(t.height_mm - expected_height(5)) < 0.1f);
    repeat(&t, 100, 0);
    assert(t.output.state == TERRAIN_COMPLETE && (t.output.flags & TERRAIN_HUMP_DONE));
    assert(t.height_mm == 0 && t.output.max_peak_mm == t.output.peak_mm);
    unsigned first_peak = t.output.max_peak_mm, first_tilt = t.output.peak_tilt_cdeg;
    repeat(&t, 200, 0);
    assert(t.output.peak_tilt_cdeg == first_tilt);
    completed(&t, 5);
    assert(t.output.peak_tilt_cdeg >= 499 && t.output.peak_tilt_cdeg <= 501);
    assert(t.output.max_peak_mm == first_peak);
    check_valid(&t);

    calibrated(&t);
    repeat(&t, 100, 10);
    float saved_height = t.height_mm;
    repeat(&t, 2000, 10);
    assert(fabsf(t.height_mm - saved_height) < 0.01f && t.output.state == TERRAIN_CREST);

    calibrated(&t);
    step(&t, 5);
    repeat(&t, 100, 0);
    assert(t.output.state == TERRAIN_LEVEL); // Debounce a single spike.
    completed(&t, 1.25f);
    assert(t.output.peak_tilt_cdeg >= 124 && t.output.peak_tilt_cdeg <= 126);
    calibrated(&t);
    repeat(&t, 100, 10);
    repeat(&t, 5, 0);
    repeat(&t, 100, 10);
    assert(!(t.output.flags & TERRAIN_HUMP_DONE) && t.output.state == TERRAIN_CREST);

    // Optional auto-zeroing is IMU-stability-only. No motor status can block it.
    terrain_init(&t);
    repeat(&t, 100, 5);
    repeat(&t, 100, 15);
    assert(t.output.pitch_cdeg > 990 && t.output.pitch_cdeg < 1010);
    terrain_init(&t);
    for (unsigned i = 0; i < 150; ++i) step(&t, i % 2 ? 4 : -4);
    assert(!t.calibrated); // Unstable pitch cannot establish a baseline.
    repeat(&t, 25, 0);
    assert(t.calibrated && fabsf(t.baseline_rad) < 0.001f);
    check_valid(&t);

    calibrated(&t);
    completed(&t, 10);
    float saved_max = t.max_peak_mm, saved_baseline = t.baseline_rad;
    repeat(&t, 30, 10);
    TerrainAccel a = {0, 0, 1, clock_ms, false};
    terrain_update(&t, &a, clock_ms);
    assert(t.output.state == TERRAIN_INVALID);
    assert(!(t.output.flags & (TERRAIN_VALID | TERRAIN_TILT_VALID | TERRAIN_HUMP_DONE)));
    assert(t.peak_tilt_rad == 0 && t.peak_mm == 0);
    repeat(&t, 20, 0);
    repeat(&t, 100, 10); // On-ramp samples cannot redefine the original zero.
    repeat(&t, 20, 0);
    assert(t.output.state == TERRAIN_INVALID);
    a.timestamp_ms = clock_ms;
    terrain_update(&t, &a, clock_ms); // New read failure resets recovery dwell.
    repeat(&t, 40, 0);
    assert(t.output.state == TERRAIN_INVALID);
    repeat(&t, 20, 0);
    assert(t.output.state == TERRAIN_LEVEL);
    check_valid(&t);
    assert(t.height_mm == 0 && t.peak_mm == 0 && t.candidate_tilt_rad == 0);
    assert(t.max_peak_mm == saved_max && t.baseline_rad == saved_baseline);
    completed(&t, 10);

    calibrated(&t);
    a = (TerrainAccel){0, 0, 1, clock_ms - 101, true};
    terrain_update(&t, &a, clock_ms);
    assert(t.output.faults & TERRAIN_TIMING_FAULT);
    calibrated(&t);
    clock_ms += 101;
    step(&t, 0);
    assert(t.output.faults & TERRAIN_TIMING_FAULT);
    calibrated(&t);
    a = (TerrainAccel){NAN, 0, 1, clock_ms, true};
    terrain_update(&t, &a, clock_ms);
    assert(t.output.faults & TERRAIN_SENSOR_FAULT);

    const float recovery_magnitudes[] = {0.85f, 1.15f};
    for (unsigned j = 0; j < 2; ++j) {
        calibrated(&t);
        step(&t, 10);
        for (unsigned i = 0; i < 100; ++i) step_scaled(&t, 0, 1.3f);
        assert(t.output.state == TERRAIN_INVALID && t.output.faults == TERRAIN_MOTION_FAULT);
        assert(t.transition_ms == 0);
        for (unsigned i = 0; i < 25; ++i) step_scaled(&t, 0, recovery_magnitudes[j]);
        assert(t.output.state == TERRAIN_INVALID);
        step_scaled(&t, 0, 0.7f);
        assert(t.transition_ms == 0);
        for (unsigned i = 0; i < 60; ++i) step_scaled(&t, 0, recovery_magnitudes[j]);
        assert(t.output.state == TERRAIN_LEVEL);
        check_valid(&t);
    }

    calibrated(&t);
    repeat(&t, 100, 10);
    float reliable_peak = t.peak_tilt_rad;
    for (unsigned i = 0; i < 6; ++i) step_scaled(&t, 80, 1.5f);
    assert(t.output.state != TERRAIN_INVALID && !(t.output.flags & TERRAIN_VALID));
    assert(t.peak_tilt_rad == reliable_peak);
    step(&t, 10); // 140 ms total unreliable interval, including return sample.
    check_valid(&t);
    assert(t.output.flags & TERRAIN_ESTIMATED);
    repeat(&t, 100, 0);
    assert(t.output.state == TERRAIN_COMPLETE && (t.output.flags & TERRAIN_ESTIMATED));
    completed(&t, 5);
    assert(!(t.output.flags & TERRAIN_ESTIMATED));

    calibrated(&t);
    repeat(&t, 100, 10);
    for (unsigned i = 0; i < 7; ++i) step_scaled(&t, 80, 1.5f);
    step(&t, 10); // 160 ms > 150 ms: discard, despite this good sample.
    assert(t.output.state == TERRAIN_INVALID && (t.output.faults & TERRAIN_MOTION_FAULT));
    repeat(&t, 40, 0);
    assert(t.output.state == TERRAIN_INVALID);
    repeat(&t, 20, 0);
    assert(t.output.state == TERRAIN_LEVEL && t.baseline_rad == 0);
    check_valid(&t);

    calibrated(&t);
    repeat(&t, 100, 10);
    repeat(&t, 20, 0);
    assert(!(t.output.flags & TERRAIN_HUMP_DONE));
    step_scaled(&t, 0, 1.5f); // Bad samples cannot advance level dwell.
    repeat(&t, 5, 0);
    assert(!(t.output.flags & TERRAIN_HUMP_DONE));
    repeat(&t, 10, 0);
    assert(t.output.flags & TERRAIN_HUMP_DONE);

    if (TERRAIN_CALIBRATION_TILT_CDEG > 0) {
        calibrated(&t);
        repeat(&t, 300, TERRAIN_CALIBRATION_TILT_CDEG * 0.01f);
        assert(fabsf(t.height_mm - 10) < 0.01f && t.output.peak_mm == 10);
    } else {
        calibrated(&t);
        completed(&t, 10);
        assert(t.output.peak_mm == 0 && t.output.max_peak_mm == 0);
        assert(!(t.output.flags & TERRAIN_VALID) && (t.output.flags & TERRAIN_TILT_VALID));
    }
    if (expected_height(80) > 255) {
        calibrated(&t);
        repeat(&t, 100, 80);
        assert(t.output.state == TERRAIN_INVALID && (t.output.faults & TERRAIN_RANGE_FAULT));
        assert(!(t.output.flags & TERRAIN_VALID));
    }
    terrain_init(&t);
    clock_ms = UINT32_MAX - 1000;
    repeat(&t, 100, 0);
    assert(t.calibrated);
    check_valid(&t);
    printf("All IMU-only terrain tests passed. (reference=%d cdeg)\n", TERRAIN_CALIBRATION_TILT_CDEG);
}
