#include "terrain_io.h"
#include "terrain_config.h"
#include "../robot_state.h"
#include "../subsystem1/telemetry.h"

void terrain_write_telemetry(const TerrainTelemetry *data)
{
    static bool previous_done, previous_invalid;
    static uint8_t previous_faults;
    static uint32_t unavailable_since;
    bool invalid = data->state == TERRAIN_INVALID;
    if (!(data->flags & TERRAIN_SIMULATED)) {
        if (invalid && (!previous_invalid || data->faults != previous_faults))
            telem_ramp_fault(data->faults, data->norm_mg, data->sample_gap_ms, data->sensor.error);
        else if (previous_invalid && !invalid && (data->flags & TERRAIN_VALID))
            telem_ramp_recovered();
        /* A Serial connection may open long after the original fault event.
         * Repeat a compact diagnostic only while unavailable, never a height. */
        if (invalid || data->state == TERRAIN_CALIBRATING) {
            if (TERRAIN_UNAVAILABLE_REPORT_MS > 0u &&
                data->timestamp_ms - unavailable_since >= TERRAIN_UNAVAILABLE_REPORT_MS) {
                telem_ramp_unavailable(data->state, data->faults, data->raw_pitch_cdeg,
                    data->baseline_cdeg, data->norm_mg, data->recovery_ms,
                    data->raw_valid, data->sensor.error);
                unavailable_since = data->timestamp_ms;
            }
        } else unavailable_since = data->timestamp_ms;
    }
    previous_invalid = invalid;
    previous_faults = data->faults;
    bool done = data->state == TERRAIN_COMPLETE && (data->flags & TERRAIN_HUMP_DONE);
    /* COMPLETE/DONE stays latched while level. Queue just its rising edge,
     * using this ramp's peak (not the maximum across earlier ramps). Do this
     * independently of snapshot publication, so a busy mutex cannot lose it. */
    if (done && !previous_done && !data->faults &&
        (data->flags & (TERRAIN_VALID | TERRAIN_SIMULATED)) == TERRAIN_VALID)
        telem_ramp_complete(data->peak_mm, (data->flags & TERRAIN_ESTIMATED) != 0);
    previous_done = done;
    (void)robot_publish_terrain(data);
}
