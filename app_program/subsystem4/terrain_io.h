#ifndef TERRAIN_IO_H
#define TERRAIN_IO_H

#include "terrain.h"

// Integration seam: replace the body with Buddy 2's timestamped snapshot.
// Return false (or valid=false) for unavailable/stale/reset encoder data.
bool buddy2_read_telemetry(uint32_t now_ms, MotorTelemetry *out);

// Bench-only controls. No physical motors are driven.
void motor_test_reset(void);
void motor_test_start(uint32_t now_ms);

// Integration seam: currently a no-op. Later publish under RobotState's lock.
// Copy the snapshot; do not retain the caller's pointer.
void terrain_write_telemetry(const TerrainTelemetry *data);

#endif
