/* Preserved blink simulation for host regression tests ONLY. */
#include "terrain_io_fake.h"

#define TEST_SPEED_MM_S 100.0f
static bool test_moving;
static uint32_t test_start_ms;

void motor_test_reset(void) {
    test_moving = false;
    test_start_ms = 0;
}

void motor_test_start(uint32_t now_ms) {
    if (!test_moving) {
        test_start_ms = now_ms;
        test_moving = true;
    }
}

bool buddy2_read_telemetry(uint32_t now_ms, MotorTelemetry *out) {
    // FAKE odometry: stationary until explicitly started, then 100 mm/s forward.
    // Suitable for hand-tilting tests only; NOT evidence of real hump height.
    *out = (MotorTelemetry){
        .distance_mm = test_moving ? (now_ms - test_start_ms) * (TEST_SPEED_MM_S / 1000.0f) : 0,
        .speed_mm_s = test_moving ? TEST_SPEED_MM_S : 0,
        .timestamp_ms = now_ms,
        .moving = test_moving,
        .valid = true,
        .simulated = true
    };
    return true;
}

void terrain_write_telemetry(const TerrainTelemetry *data) {
    (void)data;
    // TODO: publish to RobotState under Mstate; update only Buddy 4's fault bit.
    // No network calls or motor commands belong here.
}
