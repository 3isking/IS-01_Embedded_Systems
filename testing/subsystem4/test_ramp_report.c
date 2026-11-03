/* Real IMU-only terrain + IO, fake output sinks. Deliberately no RobotSnapshot,
 * motor types or robot_snapshot stub: adding an input dependency must fail. */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include "terrain.h"
#include "terrain_config.h"

#define ROBOT_STATE_H
#define TELEMETRY_H
#define E_OK 0
typedef int ER;
typedef uint8_t UB;
static int publish_result;
static unsigned publications, reports, fault_reports, recoveries, unavailable_reports;
static uint8_t peaks[16], estimates[16], last_fault;
static TerrainTelemetry last_unavailable;

static ER robot_publish_terrain(const TerrainTelemetry *out) {
    (void)out;
    ++publications;
    return publish_result;
}
static void telem_ramp_complete(UB peak, UB estimated) {
    assert(reports < sizeof(peaks));
    estimates[reports] = estimated;
    peaks[reports++] = peak;
}
static void telem_ramp_fault(UB faults, uint16_t norm, uint16_t gap, UB i2c) {
    (void)norm; (void)gap; (void)i2c;
    ++fault_reports;
    last_fault = faults;
}
static void telem_ramp_recovered(void) { ++recoveries; }
static void telem_ramp_unavailable(UB state, UB faults, int16_t pitch, int16_t baseline,
                                  uint16_t norm, uint16_t recovery, UB raw_valid, UB i2c) {
    ++unavailable_reports;
    last_unavailable = (TerrainTelemetry){.state = state, .faults = faults,
        .raw_pitch_cdeg = pitch, .baseline_cdeg = baseline, .norm_mg = norm,
        .recovery_ms = recovery, .raw_valid = raw_valid};
    last_unavailable.sensor.error = i2c;
}
#include "../../app_program/subsystem4/terrain_io.c"

#define RAD_PER_DEG (3.14159265f / 180.0f)
static uint32_t clock_ms;
static void samples(Terrain *t, unsigned count, float absolute_pitch, float g) {
    for (unsigned i = 0; i < count; ++i) {
        clock_ms += 20;
        TerrainAccel a = {g * sinf(absolute_pitch * RAD_PER_DEG), 0,
                          g * cosf(absolute_pitch * RAD_PER_DEG), clock_ms, true};
        terrain_update(t, &a, clock_ms);
        terrain_write_telemetry(&t->output);
    }
}
static void hold(Terrain *t, unsigned count, float pitch) {
    samples(t, count, pitch, 1);
}
static void complete(Terrain *t, float pitch, unsigned expected_count, uint8_t peak) {
    hold(t, 100, pitch);
    assert(reports == expected_count - 1);
    hold(t, 100, 1.90f);
    assert(t->output.state == TERRAIN_COMPLETE);
    assert(reports == expected_count && peaks[reports - 1] == peak);
    hold(t, 200, 1.90f);
    assert(reports == expected_count); // Latched COMPLETE must not spam Serial.
}

int main(void) {
    Terrain t;
    terrain_init(&t);
    hold(&t, 100, 1.90f);
    assert(reports == 0);
    hold(&t, 100, 9.60f);
    hold(&t, 200, 9.60f);
    assert(reports == 0);
    hold(&t, 100, 1.90f);
    assert(reports == 1 && peaks[0] == 10);
    hold(&t, 200, 1.90f);
    assert(reports == 1);
    complete(&t, 16.34f, 2, 23);
    complete(&t, 9.60f, 3, 10); // Per-ramp peak, not all-time 23 mm.

    hold(&t, 100, 9.60f);
    hold(&t, 5, 1.90f);
    hold(&t, 100, 9.60f);
    assert(reports == 3); // A short bounce near level isn't completion.
    clock_ms += 20;
    TerrainAccel bad = {.timestamp_ms = clock_ms};
    terrain_update(&t, &bad, clock_ms);
    terrain_write_telemetry(&t.output);
    assert(t.output.state == TERRAIN_INVALID && reports == 3);
    assert(fault_reports == 1 && last_fault == TERRAIN_SENSOR_FAULT);
    hold(&t, 100, 1.90f);
    assert(reports == 3 && recoveries == 1);
    complete(&t, 9.60f, 4, 10);

    TerrainTelemetry level = {.state = TERRAIN_LEVEL, .flags = TERRAIN_VALID};
    TerrainTelemetry done = {.state = TERRAIN_COMPLETE,
        .flags = TERRAIN_HUMP_DONE, .peak_mm = 23};
    terrain_write_telemetry(&level);
    terrain_write_telemetry(&done); // Uncalibrated height must not be reported.
    terrain_write_telemetry(&level);
    done.flags |= TERRAIN_VALID | TERRAIN_SIMULATED;
    terrain_write_telemetry(&done);
    terrain_write_telemetry(&level);
    done.flags &= ~TERRAIN_SIMULATED;
    done.faults = TERRAIN_SENSOR_FAULT;
    terrain_write_telemetry(&done);
    assert(reports == 4);
    terrain_write_telemetry(&level);
    done.faults = 0;
    publish_result = -1; // Even unavailable RobotState cannot swallow a result.
    terrain_write_telemetry(&done);
    for (unsigned i = 0; i < 100; ++i) terrain_write_telemetry(&done);
    assert(reports == 5 && peaks[4] == 23);
    publish_result = E_OK;
    terrain_write_telemetry(&done);
    assert(reports == 5 && publications > 100);

    // Pause on a brief impact; don't use its false 80-degree acceleration angle.
    terrain_init(&t);
    samples(&t, 100, 1.90f, 1);
    samples(&t, 100, 9.60f, 1);
    unsigned faults_before = fault_reports;
    float good_peak = t.peak_tilt_rad;
    samples(&t, 3, 80, 1.5f);
    assert(t.output.state != TERRAIN_INVALID);
    assert(!(t.output.flags & TERRAIN_VALID));
    assert(t.peak_tilt_rad == good_peak && fault_reports == faults_before);
    assert(t.output.raw_valid && t.output.raw_pitch_cdeg == 8000);
    assert(t.output.norm_mg == 1500 && t.output.baseline_cdeg == 190);
    samples(&t, 30, 9.60f, 1);
    assert(t.output.flags & TERRAIN_VALID);
    samples(&t, 100, 1.90f, 1);
    assert(reports == 6 && peaks[5] == 10 && estimates[5]);
    assert(t.output.state == TERRAIN_COMPLETE);

    // Sustained acceleration still invalidates and reports once. Recovery
    // depends only on healthy level IMU data, not a motor state or reset.
    samples(&t, 100, 9.60f, 1);
    samples(&t, 20, 80, 1.5f);
    assert(t.output.state == TERRAIN_INVALID && reports == 6);
    assert(fault_reports == faults_before + 1 && last_fault == TERRAIN_MOTION_FAULT);
    unsigned recovered_before = recoveries;
    samples(&t, 40, 1.90f, 1);
    assert(t.output.state == TERRAIN_INVALID);
    assert(t.output.recovery_ms > 500 && t.output.recovery_ms < 1000);
    samples(&t, 20, 1.90f, 1);
    assert(t.output.state == TERRAIN_LEVEL && (t.output.flags & TERRAIN_VALID));
    assert(recoveries == recovered_before + 1);
    samples(&t, 100, 9.60f, 1);
    samples(&t, 100, 1.90f, 1);
    assert(reports == 7 && peaks[6] == 10 && !estimates[6]);
    // A late Serial connection must still get diagnostic snapshots, at most
    // once per two seconds. No raw debug stream and no bogus height reports.
    uint32_t epoch = clock_ms + 5000;
    level.timestamp_ms = epoch;
    terrain_write_telemetry(&level);
    unsigned wait_before = unavailable_reports;
    TerrainTelemetry waiting = {.timestamp_ms = epoch + 20, .state = TERRAIN_INVALID,
        .faults = TERRAIN_MOTION_FAULT, .raw_valid = true, .raw_pitch_cdeg = 310,
        .baseline_cdeg = 190, .norm_mg = 1020, .recovery_ms = 0};
    terrain_write_telemetry(&waiting);
    assert(unavailable_reports == wait_before);
    waiting.timestamp_ms = epoch + 2000;
    terrain_write_telemetry(&waiting);
    assert(unavailable_reports == wait_before + 1);
    assert(last_unavailable.raw_valid && last_unavailable.raw_pitch_cdeg == 310);
    assert(last_unavailable.baseline_cdeg == 190 && last_unavailable.norm_mg == 1020);
    for (unsigned i = 1; i < 100; ++i) {
        waiting.timestamp_ms = epoch + 2000 + i * 20;
        terrain_write_telemetry(&waiting);
    }
    assert(unavailable_reports == wait_before + 1);
    waiting.timestamp_ms = epoch + 4000;
    waiting.raw_valid = false;
    waiting.raw_pitch_cdeg = 0;
    waiting.norm_mg = 0;
    waiting.faults = TERRAIN_SENSOR_FAULT;
    waiting.sensor.error = IMU_ADDRESS_NACK;
    terrain_write_telemetry(&waiting);
    assert(unavailable_reports == wait_before + 2 && !last_unavailable.raw_valid);
    assert(last_unavailable.sensor.error == IMU_ADDRESS_NACK && reports == 7);
    waiting.timestamp_ms = epoch + 8000;
    waiting.flags = TERRAIN_SIMULATED;
    terrain_write_telemetry(&waiting);
    assert(unavailable_reports == wait_before + 2);

    // Rate limiting must survive the millisecond clock rollover, too.
    level.timestamp_ms = UINT32_MAX - 1000;
    terrain_write_telemetry(&level);
    waiting.flags = 0;
    waiting.timestamp_ms = 0;
    terrain_write_telemetry(&waiting);
    assert(unavailable_reports == wait_before + 2);
    waiting.timestamp_ms = 1000;
    terrain_write_telemetry(&waiting);
    assert(unavailable_reports == wait_before + 3);
    waiting.state = TERRAIN_CALIBRATING;
    waiting.timestamp_ms = 3000;
    terrain_write_telemetry(&waiting);
    assert(unavailable_reports == wait_before + 4 && last_unavailable.state == TERRAIN_CALIBRATING);
    level.timestamp_ms = 3020;
    terrain_write_telemetry(&level);
    level.timestamp_ms = 10000;
    terrain_write_telemetry(&level);
    assert(unavailable_reports == wait_before + 4 && reports == 7);
    puts("IMU-only ramp reporting passed (peaks, faults, late-connection diagnostics/rate limits, no motor input).");
}
