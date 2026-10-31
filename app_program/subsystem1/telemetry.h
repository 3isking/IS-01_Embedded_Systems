#ifndef TELEMETRY_H
#define TELEMETRY_H
#include "../app.h"

/* Task context only; never blocks. Status comes from RobotState snapshots.
 * Events are bounded; overflow increments a visible dropped counter. */
enum { TELEM_SRC_MOTOR = 1, TELEM_SRC_ULTRA, TELEM_SRC_LINE,
       TELEM_SRC_BARCODE, TELEM_SRC_IMU, TELEM_SRC_NAV };
enum { TELEM_EVT_OBSTACLE = 1, TELEM_EVT_CLEAR, TELEM_EVT_STALL,
       TELEM_EVT_BARCODE, TELEM_EVT_STATE, TELEM_EVT_HUMP };

IMPORT ER telemetry_init(void);
IMPORT void telem_log(UB src, UB evt, H value);
IMPORT void telem_barcode_edge(UH raw, UW width_us, UW narrow_us, UB classification);
IMPORT void telem_barcode_debug_drain(void); /* low-priority task only */
IMPORT void telem_barcode(const char *text); /* validated Code 39, <=32 chars */
#endif
