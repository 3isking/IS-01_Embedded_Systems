/* Terrain owns I2C1 only; it consumes measured odometry and publishes status.
 * It never starts fake travel or commands PWM. See integration guide for the
 * missing encoder dependency and the LSM303D versus LSM303DLHC hardware gate. */
#include "../robot_state.h"
#include "drv_lsm303d.h"
#include "terrain_io.h"

#define S4_PRI_TERRAIN 18
#define S4_SAMPLE_MS 20

static void terrain_task(INT stacd, void *exinf)
{
    (void)stacd; (void)exinf;
    Terrain terrain;
    terrain_init(&terrain);
    bool sensor_ready = false;
    uint32_t sensor_since = robot_now_ms() - 1000;
    for (;;) {
        UW start = robot_now_ms();
        TerrainAccel accel = {0};
        MotorTelemetry motor = {0};
        if (!sensor_ready && start - sensor_since >= 1000) {
            sensor_ready = lsm303d_init();
            sensor_since = robot_now_ms();
        }
        if (sensor_ready && robot_now_ms() - sensor_since >= 100 &&
            !lsm303d_read_acceleration(&accel)) {
            sensor_ready = false;
            sensor_since = robot_now_ms();
        }
        UW now = robot_now_ms();
        if (!buddy2_read_telemetry(now, &motor)) motor.valid = false;
        terrain_update(&terrain, &accel, &motor, now);
        terrain_write_telemetry(&terrain.output);
        robot_wait_period(start, S4_SAMPLE_MS, FALSE);
    }
}

EXPORT ER subsystem4_init(void) { return E_OK; }
EXPORT ER subsystem4_start(void)
{
    ID tid = app_start_task(terrain_task, S4_PRI_TERRAIN, 0, "terrain_task");
    return tid < E_OK ? tid : E_OK;
}
