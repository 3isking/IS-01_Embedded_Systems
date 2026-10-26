/* Entry module adapted from INF2004/Proj/blink/main.c.
 * The kernel calls subsystem4_init()/subsystem4_start(), not a second main().
 * The original main loop runs in terrain_task; the kernel owns USB stdio,
 * scheduling and startup of the other subsystems.
 */
#include "../app.h"
#include "drv_lsm303d.h"
#include "terrain_io.h"

#define S4_PRI_TERRAIN 18
#define S4_SAMPLE_MS   20

static uint32_t now_ms(void)
{
    SYSTIM now;
    tk_get_otm(&now); /* monotonic operating time, not adjustable wall clock */
    return now.lo;
}

static void terrain_task(INT stacd, void *exinf)
{
    (void)stacd;
    (void)exinf;
    tk_dly_tsk(2000);
    tm_printf((UB*)"S4: SIMULATED travel. Keep level and still for calibration. SA0 -> GND.\n");
    Terrain terrain;
    terrain_init(&terrain);
    motor_test_reset();
    bool sensor_ready = false, motion_armed = false;
    uint32_t sensor_since = now_ms() - 1000, motion_since = 0, last_log = 0;
    uint8_t last_state = TERRAIN_CALIBRATING;

    for (;;) {
        uint32_t cycle_start = now_ms();
        TerrainAccel accel = {0};
        MotorTelemetry motor = {0};
        uint32_t now = cycle_start;
        if (!sensor_ready && now - sensor_since >= 1000) {
            sensor_ready = lsm303d_init();
            sensor_since = now_ms();
        }
        if (sensor_ready && now_ms() - sensor_since >= 100 &&
            !lsm303d_read_acceleration(&accel)) {
            sensor_ready = false;
            sensor_since = now_ms();
        }
        now = now_ms();
        if (motion_armed && now - motion_since >= 500) motor_test_start(now);
        if (!buddy2_read_telemetry(now, &motor)) motor.valid = false;
        terrain_update(&terrain, &accel, &motor, now);
        const TerrainTelemetry *out = &terrain.output;
        if (out->state == TERRAIN_INVALID && motion_armed) {
            motor_test_reset(); /* pauses fake travel only */
            motion_armed = false;
        }
        if (out->state == TERRAIN_LEVEL && !motion_armed) {
            motion_armed = true;
            motion_since = now;
            tm_printf((UB*)"S4: Terrain ready: fake travel starts in 0.5 s. Tilt +10 -> 0 -> -10 -> 0 deg.\n");
        }
        terrain_write_telemetry(out); /* original integration seam: still a no-op */
        if (now - last_log >= 200 || out->state != last_state) {
            /* tm_printf does not implement %f. Format centidegrees as integers,
             * including the sign for negative angles smaller than one degree. */
            INT pitch = out->pitch_cdeg;
            UINT magnitude = pitch < 0 ? -pitch : pitch;
            tm_printf((UB*)"S4: %s | pitch=%c%u.%02u deg height=%u peak=%u max=%u mm | valid=%u simulated=%u fault=0x%02X\n",
                      terrain_state_name(out->state), pitch < 0 ? '-' : '+',
                      magnitude / 100, magnitude % 100,
                      (UINT)out->height_mm, (UINT)out->peak_mm, (UINT)out->max_peak_mm,
                      (UINT)!!(out->flags & TERRAIN_VALID),
                      (UINT)!!(out->flags & TERRAIN_SIMULATED), (UINT)out->faults);
            if (out->state == TERRAIN_INVALID && last_state != TERRAIN_INVALID)
                tm_printf((UB*)"S4: Hold still at original level for 1 s to recover; partial hump discarded.\n");
            last_log = now;
            last_state = out->state;
        }
        uint32_t elapsed = now_ms() - cycle_start;
        /* This kernel adds one tick to relative delays (timer.c).
         * Compensate to target 50 Hz rather than 33 Hz with its 10 ms tick.
         * Always yield after an overrun; never busy-wait to catch up. */
        uint32_t remaining = elapsed < S4_SAMPLE_MS ? S4_SAMPLE_MS - elapsed : 0;
        tk_dly_tsk(remaining > CNF_TIMER_PERIOD ? remaining - CNF_TIMER_PERIOD : 1);
    }
}

EXPORT ER subsystem4_init(void)
{
    /* No shared kernel objects are needed yet. Keep sensor initialization,
     * the 2 s USB settling delay and calibration inside the task, so they
     * cannot block the application's two-phase subsystem startup. */
    return E_OK;
}

EXPORT ER subsystem4_start(void)
{
    T_CTSK task = {0};
    task.task = terrain_task;
    task.itskpri = S4_PRI_TERRAIN;
    task.stksz = TASK_STACK_SIZE;
    task.tskatr = TA_HLNG | TA_RNG3; /* no affinity: either core */

    ID tid = tk_cre_tsk(&task);
    if (tid < E_OK) return tid;

    ER er = tk_sta_tsk(tid, 0);
    if (er < E_OK) {
        /* Do not leak a dormant task or report success if starting fails. */
        tk_del_tsk(tid);
    }
    return er;
}
