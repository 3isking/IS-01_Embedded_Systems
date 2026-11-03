#ifndef IMU_DIAGNOSTICS_H
#define IMU_DIAGNOSTICS_H

#include <stdint.h>

enum { IMU_NONE, IMU_LSM303D, IMU_DLHC_COMPAT };
enum {
    IMU_OK, IMU_NOT_PROBED, IMU_RESET_TIMEOUT, IMU_DISABLE_TIMEOUT,
    IMU_TRANSFER_TIMEOUT, IMU_ADDRESS_NACK, IMU_DATA_NACK, IMU_BUS_ABORT,
    IMU_FIFO_ERROR, IMU_SHORT_READ, IMU_NO_MATCH, IMU_CONFIG_ERROR
};

/* Captured only by terrain_task and copied through RobotState. Probe order:
 * 0x1e, 0x1d (LSM303D), 0x19, 0x18 (DLHC/LIS3DH-compatible accelerometer).
 * Probe IDs are meaningful only when the corresponding result is IMU_OK. */
typedef struct {
    uint32_t abort_source;
    uint16_t attempts;
    uint8_t kind, address, error, pins; // pins: bit0=SDA GP2, bit1=SCL GP3.
    uint8_t probe_id[4], probe_error[4];
} ImuDiagnostics;

#endif
