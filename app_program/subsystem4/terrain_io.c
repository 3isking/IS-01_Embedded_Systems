#include "terrain_io.h"
#include "../robot_state.h"

bool buddy2_read_telemetry(uint32_t now_ms, MotorTelemetry *out)
{
    RobotSnapshot snapshot;
    *out = (MotorTelemetry){0};
    if (robot_snapshot(&snapshot) != E_OK) return false;
    const RobotMotor *m = &snapshot.motor;
    *out = (MotorTelemetry){
        .distance_mm = m->distance_mm,
        .speed_mm_s = m->speed_mm_s,
        .timestamp_ms = m->timestamp_ms,
        .moving = m->left_duty != 0 || m->right_duty != 0,
        .valid = m->measured_valid && now_ms - m->timestamp_ms <= 100,
        .simulated = false
    };
    /* Encoder capture/calibration is not implemented. Duty != measured speed;
     * leave height invalid rather than silently retain bench-only fake travel. */
    return out->valid;
}

void terrain_write_telemetry(const TerrainTelemetry *data)
{
    (void)robot_publish_terrain(data);
}
