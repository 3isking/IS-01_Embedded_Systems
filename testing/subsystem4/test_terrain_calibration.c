/* Production calibration: IMU + clock only, no motor/snapshot/test odometry. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "terrain.h"
#include "terrain_config.h"

#define RAD_PER_DEG (3.14159265f / 180.0f)
static uint32_t clock_ms;

static void sample(Terrain *t, float x_g, float y_g, float z_g) {
    clock_ms += 20;
    TerrainAccel a = {x_g, y_g, z_g, clock_ms, true};
    terrain_update(t, &a, clock_ms);
}

static void hold(Terrain *t, unsigned count, float absolute_deg) {
    for (unsigned i = 0; i < count; ++i)
        sample(t, sinf(absolute_deg * RAD_PER_DEG), 0, cosf(absolute_deg * RAD_PER_DEG));
}

static void failed_read(Terrain *t) {
    clock_ms += 20;
    TerrainAccel a = {.timestamp_ms = clock_ms, .valid = false};
    terrain_update(t, &a, clock_ms);
    assert(!(t->output.flags & (TERRAIN_VALID | TERRAIN_TILT_VALID)));
    assert(!t->output.raw_valid); // Missing reads cannot expose a stale angle as fresh.
}

int main(void) {
    assert(TERRAIN_USE_PRESET_BASELINE == 1);
    assert(TERRAIN_RAW_DEBUG == 0 && TERRAIN_SERIAL_DEBUG == 0);
    assert(TERRAIN_REST_PITCH_CDEG == 190);
    assert(TERRAIN_1CM_PITCH_CDEG == 960);
    assert(TERRAIN_CALIBRATION_TILT_CDEG == 770);
    assert(TERRAIN_23MM_PITCH_CDEG == 1634);
    assert(TERRAIN_SECOND_CALIBRATION_TILT_CDEG == 1444);
    assert(TERRAIN_SECOND_HEIGHT_MM == 23);

    Terrain t;
    terrain_init(&t);
    assert(!t.calibrated && !(t.output.flags & TERRAIN_VALID));
    // Warm-up failures cannot block the first healthy preset-baseline sample.
    for (unsigned i = 0; i < 20; ++i) failed_read(&t);
    assert(!t.calibrated);
    hold(&t, 1, 1.90f);
    assert(t.calibrated && (t.output.flags & TERRAIN_VALID));
    assert(t.output.faults == 0 && abs(t.output.pitch_cdeg) <= 1);
    assert(t.output.raw_valid && t.output.raw_pitch_cdeg == 190 && t.output.baseline_cdeg == 190);
    assert(fabsf(t.baseline_rad / RAD_PER_DEG - 1.90f) < 0.001f);

    const float rest[][3] = {
        {33, -36, 1019}, {38, -38, 1021}, {31, -36, 1021},
        {35, -34, 1020}, {30, -33, 1018}, {36, -36, 1017},
        {32, -37, 1016}, {34, -36, 1020}, {26, -43, 1019}
    };
    for (unsigned j = 0; j < sizeof(rest) / sizeof(rest[0]); ++j) {
        for (unsigned i = 0; i < 50; ++i)
            sample(&t, rest[j][0] / 1000, rest[j][1] / 1000, rest[j][2] / 1000);
        assert(t.output.state == TERRAIN_LEVEL);
        assert(t.output.height_mm == 0 && t.output.peak_mm == 0);
    }

    hold(&t, 150, 9.60f);
    assert(t.output.state == TERRAIN_CREST);
    assert(abs(t.output.pitch_cdeg - 770) <= 1);
    assert(t.output.height_mm == 10 && t.output.peak_mm == 10);
    hold(&t, 200, 9.60f);
    assert(t.output.height_mm == 10); // No time/wheel-travel integration.

    const float ramp[][3] = {
        {170, -46, 1013}, {168, -48, 1006}, {172, -46, 1007},
        {171, -47, 1006}, {172, -45, 1006}
    };
    for (unsigned j = 0; j < sizeof(ramp) / sizeof(ramp[0]); ++j) {
        for (unsigned i = 0; i < 50; ++i)
            sample(&t, ramp[j][0] / 1000, ramp[j][1] / 1000, ramp[j][2] / 1000);
        assert(t.output.height_mm == 10 && t.output.peak_mm == 10);
    }
    hold(&t, 100, 5.0f);
    assert(t.output.state == TERRAIN_DESCENDING);
    assert(t.output.height_mm == 4 && t.output.peak_mm == 10);
    hold(&t, 100, 1.44f); // Lower end of observed rest noise still completes.
    assert(t.output.state == TERRAIN_COMPLETE);
    assert(t.output.flags & TERRAIN_HUMP_DONE);
    assert(t.output.height_mm == 0 && t.output.peak_mm == 10 && t.output.max_peak_mm == 10);

    // Booting on the ramp cannot redefine that angle as zero.
    terrain_init(&t);
    TerrainAccel a = {sinf(9.60f * RAD_PER_DEG), 0, cosf(9.60f * RAD_PER_DEG), clock_ms, true};
    terrain_update(&t, &a, clock_ms);
    assert(t.calibrated && (t.output.flags & TERRAIN_VALID));
    hold(&t, 100, 9.60f);
    assert(t.output.peak_mm == 10 && abs(t.output.pitch_cdeg - 770) <= 1);
    hold(&t, 100, 1.90f);
    assert(t.output.state == TERRAIN_COMPLETE);

    hold(&t, 150, 16.34f);
    assert(t.output.height_mm == 23 && t.output.peak_mm == 23);
    assert(fabsf(t.height_mm - 23) < 0.01f);
    const float tall_ramp[][3] = {
        {288, -40, 979}, {291, -34, 979}, {285, -35, 982},
        {287, -34, 984}, {289, -37, 983}
    };
    for (unsigned j = 0; j < sizeof(tall_ramp) / sizeof(tall_ramp[0]); ++j) {
        for (unsigned i = 0; i < 50; ++i)
            sample(&t, tall_ramp[j][0] / 1000, tall_ramp[j][1] / 1000, tall_ramp[j][2] / 1000);
        assert(t.output.height_mm == 23 && t.output.peak_mm == 23);
    }
    hold(&t, 100, 1.90f);
    assert(t.output.max_peak_mm == 23 && t.output.height_mm == 0);

    float first_sin = sinf(7.70f * RAD_PER_DEG), second_sin = sinf(14.44f * RAD_PER_DEG);
    float two_cm = 1.90f + asinf(first_sin + 10.0f / 13.0f * (second_sin - first_sin)) / RAD_PER_DEG;
    hold(&t, 150, two_cm);
    assert(t.output.height_mm == 20 && t.output.peak_mm == 20);
    hold(&t, 100, 1.90f);
    assert(t.output.max_peak_mm == 23);
    failed_read(&t);
    assert(t.output.state == TERRAIN_INVALID);
    hold(&t, 100, 9.60f); // Cannot recover by re-zeroing on the ramp.
    assert(t.output.state == TERRAIN_INVALID);
    hold(&t, 100, 1.90f);
    assert(t.output.state == TERRAIN_LEVEL && (t.output.flags & TERRAIN_VALID));
    assert(t.output.max_peak_mm == 23);
    assert(fabsf(t.baseline_rad / RAD_PER_DEG - 1.90f) < 0.001f);

    terrain_init(&t);
    hold(&t, 100, 1.90f);
    float five_mm = 1.90f + asinf(first_sin * 0.5f) / RAD_PER_DEG;
    hold(&t, 150, five_mm);
    assert(fabsf(t.height_mm - 5) < 0.01f);
    hold(&t, 150, 9.599f);
    float below = t.height_mm;
    hold(&t, 150, 9.601f);
    assert(below <= 10 && t.height_mm >= 10 && t.height_mm - below < 0.01f);
    float thirty_mm = 1.90f + asinf(second_sin + 7.0f / 13.0f * (second_sin - first_sin)) / RAD_PER_DEG;
    hold(&t, 150, thirty_mm);
    assert(fabsf(t.height_mm - 30) < 0.01f);

    puts("Preset IMU-only calibration passed (rest, 10/23 mm logs, interpolation, noise, startup/recovery).");
}
