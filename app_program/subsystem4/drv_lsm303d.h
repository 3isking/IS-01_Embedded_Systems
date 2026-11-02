#ifndef DRV_LSM303D_H
#define DRV_LSM303D_H

#include "terrain.h"

/* Owned exclusively by terrain_task: I2C1, SDA GP2, SCL GP3.
 * ID-gated LSM303D (0x1d/0x1e) and DLHC/LIS3DH-compatible (0x19/0x18).
 * Chip-specific configuration/scaling; unknown IDs are never programmed.
 * No Pico SDK runtime or kernel I2C device driver is used. */
bool lsm303d_init(void);
bool lsm303d_read_acceleration(TerrainAccel *sample);
// Driver state getter is terrain_task-only; no cross-task register access.
void lsm303d_get_diagnostics(ImuDiagnostics *out);
// Pure names may be used by the low-priority console task.
const char *lsm303d_kind_name(uint8_t kind);
const char *lsm303d_error_name(uint8_t error);

#endif
