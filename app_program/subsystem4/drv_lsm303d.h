#ifndef DRV_LSM303D_H
#define DRV_LSM303D_H

#include "terrain.h"

/* Owned exclusively by terrain_task: I2C1, SDA GP2, SCL GP3, SA0 GND.
 * This is an LSM303D driver (not the different LSM303DLHC register map).
 * No Pico SDK runtime or kernel I2C device driver is used. */
bool lsm303d_init(void);
bool lsm303d_read_acceleration(TerrainAccel *sample);

#endif
