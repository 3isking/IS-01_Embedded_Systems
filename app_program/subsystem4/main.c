/* Terrain owns I2C1 only; it estimates front-ball height from peak body tilt.
 * It never starts fake travel or commands PWM. See terrain_config.h for the
 * 1 cm reference tilt; ID-gated D/DLHC-compatible detection has bus diagnostics. */
#include "../robot_state.h"
#include "../runtime_stats.h"
#include "drv_lsm303d.h"
#include "terrain_io.h"
#include "terrain_config.h"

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
        UW work_start = in_w(TIMER_TIMERAWL);
        runtime_begin(&runtime_terrain, work_start, S4_SAMPLE_MS * 1000u);
        UW start = robot_now_ms();
        TerrainAccel accel = {0};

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
#if TERRAIN_RAW_DEBUG
        terrain_read_raw(&terrain.output, &accel, now);
#else
        terrain_update(&terrain, &accel, now);
#endif
        lsm303d_get_diagnostics(&terrain.output.sensor);
        terrain_write_telemetry(&terrain.output);
        runtime_end(&runtime_terrain, work_start, in_w(TIMER_TIMERAWL));
        robot_wait_period(start, S4_SAMPLE_MS, FALSE);
    }
}

EXPORT ER subsystem4_init(void) { return E_OK; }
EXPORT ER subsystem4_start(void)
{
    ID tid = app_start_task(terrain_task, S4_PRI_TERRAIN, 0, "terrain_task");
    return tid < E_OK ? tid : E_OK;
}
