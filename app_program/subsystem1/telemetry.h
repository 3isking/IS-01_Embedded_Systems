#ifndef TELEMETRY_H
#define TELEMETRY_H
#include "../app.h"
#include "../subsystem3/barcode_debug.h"
#include "../subsystem3/barcode_capture.h"
#include "../subsystem3/barcode_adc.h"
#include "../subsystem3/barcode_decode.h"

/* Task context only; never blocks. Status comes from RobotState snapshots.
 * Events are bounded; overflow increments a visible dropped counter. */
enum { TELEM_SRC_MOTOR = 1, TELEM_SRC_ULTRA, TELEM_SRC_LINE,
       TELEM_SRC_BARCODE, TELEM_SRC_IMU, TELEM_SRC_NAV };
enum { TELEM_EVT_OBSTACLE = 1, TELEM_EVT_CLEAR, TELEM_EVT_STALL,
       TELEM_EVT_BARCODE, TELEM_EVT_STATE, TELEM_EVT_HUMP,
       TELEM_EVT_SIDE,  /* obstacle decision: 0 stay, 1 left, 2 right */
       TELEM_EVT_WHY }; /* reason: OBS_WHY_xxx in subsystem5/obstacle_decision.h */

IMPORT ER telemetry_init(void);
IMPORT void telem_log(UB src, UB evt, H value);
/* Return 1 only after copying the batch; caller retains it on backpressure. */
IMPORT int telem_barcode_runs(const BarcodeRunBatch *batch);
/* Return 1 after copying; 0 when the queue is full (caller counts the loss). */
IMPORT int telem_barcode_adc(const BarcodeAdcBatch *batch);
/* GP28 decoder results (bars, frames). 1 after copying; 0 when full: the
 * caller keeps its cursor and retries. */
IMPORT int telem_barcode_decode(const BarcodeDecodeBatch *batch);
IMPORT void telem_barcode_debug(const BarcodeDebug *record);
IMPORT void telem_barcode_debug_drain(void); /* low-priority task only */
/* Ramp results and low-rate health notices have a dedicated bounded queue,
 * independent of MQTT/debug flags.
 * Producer never blocks; console formatting runs only in the status task. */
IMPORT void telem_ramp_complete(UB peak_mm, UB estimated);
IMPORT void telem_ramp_fault(UB faults, UH norm_mg, UH gap_ms, UB i2c_error);
IMPORT void telem_ramp_recovered(void);
IMPORT void telem_ramp_unavailable(UB state, UB faults, H pitch_cdeg, H baseline_cdeg,
                                   UH norm_mg, UH recovery_ms, UB raw_valid, UB i2c_error);
IMPORT void telem_ramp_drain(void); /* low-priority task only */
#endif
