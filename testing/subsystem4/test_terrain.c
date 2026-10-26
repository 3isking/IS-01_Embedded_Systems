// From project root: bash tools/test_terrain.sh
// Host regression tests copied from blink/tests/test_terrain.c.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "terrain.h"
#include "terrain_io_fake.h"

static uint32_t clock_ms;
static float distance_mm;

static void step_scaled(Terrain *t, float pitch_deg, bool moving, float magnitude_g) {
    clock_ms += 20;
    if (moving) distance_mm += 2; // 100 mm/s at 50 Hz.
    float pitch = pitch_deg * 3.14159265f / 180;
    TerrainAccel a = {magnitude_g * sinf(pitch), 0,
                      magnitude_g * cosf(pitch), clock_ms, true};
    MotorTelemetry m = {distance_mm, moving ? 100 : 0, clock_ms, moving, true, true};
    terrain_update(t, &a, &m, clock_ms);
}

static void step(Terrain *t, float pitch_deg, bool moving) {
    step_scaled(t, pitch_deg, moving, 1.0f);
}

static void repeat(Terrain *t, unsigned n, float pitch, bool moving) {
    for (unsigned i = 0; i < n; ++i) step(t, pitch, moving);
}

static void calibrated(Terrain *t) {
    clock_ms = 0;
    distance_mm = 0;
    terrain_init(t);
    repeat(t, 24, 0, false);
    assert(!t->calibrated);
    step(t, 0, false);
    assert(t->calibrated);
    assert(t->output.state == TERRAIN_LEVEL);
    assert(t->output.flags & TERRAIN_VALID);
}

int main(void) {
    Terrain t;
    calibrated(&t);
    repeat(&t, 100, 0, true);
    assert(t.output.state == TERRAIN_LEVEL && t.output.peak_mm == 0);

    // Tilting without wheel travel must not create a hump or height.
    repeat(&t, 100, 15, false);
    assert(t.output.state == TERRAIN_LEVEL && t.output.peak_mm == 0);
    assert(t.output.pitch_cdeg > 1490);

    // 200 mm up a 10-degree ramp gives ~34.7 mm. Filter/onset cause small bias.
    calibrated(&t);
    repeat(&t, 100, 10, true);
    assert(t.output.state == TERRAIN_ASCENDING);
    assert(t.peak_mm > 30 && t.peak_mm < 36);
    repeat(&t, 100, 0, true);
    assert(t.output.state == TERRAIN_CREST); // Flat top is not completion.
    assert(!(t.output.flags & TERRAIN_HUMP_DONE));
    repeat(&t, 100, -10, true);
    assert(t.output.state == TERRAIN_DESCENDING);
    repeat(&t, 100, 0, true);
    assert(t.output.state == TERRAIN_COMPLETE);
    assert(t.output.flags & TERRAIN_HUMP_DONE);
    assert(t.output.max_peak_mm == t.output.peak_mm);
    assert(fabsf(t.height_mm) < 5);
    unsigned first_peak = t.output.max_peak_mm;
    repeat(&t, 100, 5, true);
    assert(!(t.output.flags & TERRAIN_HUMP_DONE));
    repeat(&t, 100, -5, true);
    repeat(&t, 100, 0, true);
    assert(t.output.state == TERRAIN_COMPLETE);
    assert(t.output.max_peak_mm == first_peak);

    // A single positive spike at the crest must not announce a second ascent.
    calibrated(&t);
    repeat(&t, 100, 10, true);
    repeat(&t, 100, 0, true);
    assert(t.output.state == TERRAIN_CREST);
    step(&t, 20, true); // Filtered pitch briefly exceeds +3 degrees.
    assert(t.output.pitch_cdeg > 300);
    assert(t.output.state == TERRAIN_CREST);
    for (unsigned i = 0; i < 30; ++i) {
        step(&t, -10, true);
        assert(t.output.state != TERRAIN_ASCENDING);
    }
    assert(t.output.state == TERRAIN_DESCENDING);
    assert(t.output.pitch_cdeg < -900);
    float descent_height = t.height_mm;
    repeat(&t, 20, -10, true);
    assert(t.height_mm < descent_height);
    repeat(&t, 5, 20, true); // A short bounce during descent must not end the hump.
    assert(t.output.state == TERRAIN_DESCENDING);
    repeat(&t, 30, -10, true);
    repeat(&t, 100, 0, true);
    assert(t.output.state == TERRAIN_COMPLETE);

    // Sustained positive pitch really is another uphill section, not descent.
    calibrated(&t);
    repeat(&t, 100, 10, true);
    repeat(&t, 100, 0, true);
    repeat(&t, 30, 5, true);
    assert(t.output.state == TERRAIN_ASCENDING);
    repeat(&t, 30, 4, true); // Decreasing pitch, but still nose up.
    assert(t.output.state == TERRAIN_ASCENDING);

    // Static mounting offset is removed during calibration.
    terrain_init(&t);
    repeat(&t, 100, 5, false);
    repeat(&t, 100, 15, false);
    assert(t.output.pitch_cdeg > 990 && t.output.pitch_cdeg < 1010);

    // Moving during startup must not establish a baseline.
    terrain_init(&t);
    repeat(&t, 150, 0, true);
    assert(!t.calibrated);
    repeat(&t, 100, 0, false);
    assert(t.calibrated);

    // Fail during a new hump; retain the maximum from a previously completed one.
    calibrated(&t);
    repeat(&t, 100, 10, true);
    repeat(&t, 100, -10, true);
    repeat(&t, 100, 0, true);
    assert(t.output.state == TERRAIN_COMPLETE);
    float saved_max = t.max_peak_mm;
    float saved_baseline = t.baseline_rad;
    repeat(&t, 30, 10, true);
    TerrainAccel a = {0, 0, 1, clock_ms, false};
    MotorTelemetry m = {distance_mm, 0, clock_ms, false, true, false};
    terrain_update(&t, &a, &m, clock_ms);
    assert(t.output.state == TERRAIN_INVALID);
    assert(!(t.output.flags & TERRAIN_VALID));
    repeat(&t, 100, 0, true); // Healthy but moving: cannot recover.
    assert(t.output.state == TERRAIN_INVALID);
    repeat(&t, 100, 10, false); // Stationary on a slope: cannot redefine zero.
    assert(t.output.state == TERRAIN_INVALID);
    repeat(&t, 20, 0, false); // Less than 1 s of stationary, level samples.
    assert(t.output.state == TERRAIN_INVALID);
    a.timestamp_ms = clock_ms;
    m.timestamp_ms = clock_ms;
    m.distance_mm = distance_mm;
    terrain_update(&t, &a, &m, clock_ms); // Another read failure resets the dwell.
    repeat(&t, 40, 0, false);
    assert(t.output.state == TERRAIN_INVALID);
    repeat(&t, 20, 0, false);
    assert(t.output.state == TERRAIN_LEVEL);
    assert(t.output.flags & TERRAIN_VALID);
    assert(!(t.output.flags & TERRAIN_HUMP_DONE));
    assert(t.output.faults == 0);
    assert(t.height_mm == 0 && t.peak_mm == 0 && t.candidate_height_mm == 0);
    assert(t.max_peak_mm == saved_max && t.baseline_rad == saved_baseline);
    assert(t.output.max_peak_mm == (uint8_t)lroundf(saved_max));
    repeat(&t, 100, 10, true); // New hump can be measured after recovery.
    assert(t.output.state == TERRAIN_ASCENDING);
    assert(t.peak_mm > 30 && t.peak_mm < 36);

    calibrated(&t);
    a = (TerrainAccel){0, 0, 1, clock_ms - 101, true};
    m = (MotorTelemetry){0, 0, clock_ms, false, true, false};
    terrain_update(&t, &a, &m, clock_ms);
    assert(t.output.faults & TERRAIN_TIMING_FAULT);

    calibrated(&t);
    distance_mm = -10; // Encoder reset/reverse movement.
    step(&t, 0, false);
    assert(t.output.faults & TERRAIN_ODOMETRY_FAULT);

    calibrated(&t);
    a = (TerrainAccel){0, 0, 2, clock_ms, true};
    m = (MotorTelemetry){0, 0, clock_ms, false, true, false};
    terrain_update(&t, &a, &m, clock_ms);
    assert(t.output.faults & TERRAIN_MOTION_FAULT);

    // Regression: 0x08 must clear for otherwise-valid stationary samples even
    // outside the old, overly strict recovery-only range of 0.9..1.1 g.
    const float recovery_magnitudes[] = {0.85f, 1.15f};
    for (unsigned j = 0; j < 2; ++j) {
        calibrated(&t);
        for (unsigned i = 0; i < 100; ++i) step_scaled(&t, 0, false, 1.3f);
        assert(t.output.state == TERRAIN_INVALID);
        assert(t.output.faults == TERRAIN_MOTION_FAULT);
        assert(t.transition_ms == 0); // Persistent bad acceleration never clears.
        for (unsigned i = 0; i < 25; ++i) {
            step_scaled(&t, 0, false, recovery_magnitudes[j]);
        }
        assert(t.output.state == TERRAIN_INVALID); // Full dwell still required.
        step_scaled(&t, 0, false, 0.7f); // A new bad sample resets recovery.
        assert(t.transition_ms == 0);
        for (unsigned i = 0; i < 60; ++i) {
            step_scaled(&t, 0, false, recovery_magnitudes[j]);
        }
        assert(t.output.state == TERRAIN_LEVEL);
        assert(t.output.flags & TERRAIN_VALID);
        assert(t.output.faults == 0);
    }

    calibrated(&t);
    repeat(&t, 400, 30, true);
    assert(t.output.state == TERRAIN_INVALID);
    assert(t.output.faults & TERRAIN_RANGE_FAULT);
    assert(t.output.peak_mm == 255); // Saturation, not wraparound.

    // Unsigned clock subtraction works over the millisecond counter rollover.
    terrain_init(&t);
    clock_ms = UINT32_MAX - 1000;
    distance_mm = 0;
    repeat(&t, 100, 0, false);
    assert(t.calibrated);

    motor_test_reset();
    assert(buddy2_read_telemetry(1000, &m));
    assert(m.valid && m.simulated && !m.moving && m.distance_mm == 0);
    motor_test_start(1000);
    assert(buddy2_read_telemetry(2000, &m));
    assert(m.moving && fabsf(m.distance_mm - 100) < 0.001f);
    terrain_write_telemetry(&t.output); // Dummy sink must not change the snapshot.
    puts("All terrain tests passed.");
}
