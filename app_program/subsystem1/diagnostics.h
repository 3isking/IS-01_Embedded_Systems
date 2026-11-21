#ifndef ROBOT_DIAGNOSTICS_H
#define ROBOT_DIAGNOSTICS_H
#include "../app.h"

/* Fixed-size, task-context-only records. Producers never format or wait.
 * Result/fault records have a separate queue from replaceable routine data. */
enum {
    DIAG_ODO, DIAG_ENCODER_FAULT, DIAG_MOTION_PHASE, DIAG_MOTION_WAIT,
    DIAG_BARCODE, /* value: char, dir, fit, error, narrow16, wide16 */
    DIAG_US_CHANGE, DIAG_US_SAMPLE, DIAG_US_ERROR, DIAG_US_TIMING,
    DIAG_ENCODER_CAPTURE, DIAG_ENCODER_BYPASS,
    DIAG_OBSTACLE_BYPASS, /* value: phase, why, side, out_mm, pass_mm, attempt */
    DIAG_BYPASS_SKIP,     /* value: reason, stale, decision#, side, age, mode, failures */
    DIAG_JUNCTION_PHASE   /* value: stage, action, mode, left/right duty, encoder valid */
};
typedef struct {
    UW kind;
    union { W value[12]; char text[33]; } data;
} RobotDiagnostic;
ER diagnostics_init(void);
ER diagnostics_start(void);
BOOL diagnostic_send(const RobotDiagnostic *record); /* FALSE on bounded overflow */
#endif
