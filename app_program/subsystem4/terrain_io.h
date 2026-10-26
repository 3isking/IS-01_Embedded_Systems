#ifndef TERRAIN_IO_H
#define TERRAIN_IO_H
#include "terrain.h"
/* Timestamped measured odometry only. False until the motor subsystem has
 * real encoder capture and calibrated geometry; no production simulation. */
bool buddy2_read_telemetry(uint32_t now_ms, MotorTelemetry *out);
void terrain_write_telemetry(const TerrainTelemetry *data);
#endif
