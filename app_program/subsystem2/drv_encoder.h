#ifndef DRV_ENCODER_H
#define DRV_ENCODER_H
#include "../app.h"

typedef enum {
    ENCODER_READ_NOT_READY = 0,
    ENCODER_READ_OK,
    ENCODER_READ_CAPTURE_INVALID,
    ENCODER_READ_SNAPSHOT_BUSY
} EncoderReadStatus;

typedef struct {
    EncoderReadStatus read_status; /* counters trustworthy only for OK/CAPTURE_INVALID */
    W left_count, right_count; /* normalised: positive = vehicle forward */
    UW left_invalid, right_invalid; /* captures beyond the glitch budget (latched) */
    UW left_glitches, right_glitches; /* every ambiguous capture, tolerated or not */
    BOOL valid; /* false before init or once a wheel exceeds ENCODER_GLITCH_LIMIT */
} EncoderReading;

/* Initialise ONLY on core 0, via us_init after Echo registration. */
ER encoder_init(void);
void encoder_read(EncoderReading *out); /* coherent snapshot from either core */

/* First ambiguous capture per wheel (even if tolerated), immutable until reset. Reasons are the
 * ENCODER_CAPTURE_* bit flags in encoder_decode.h. Captured phase is derived
 * from latched edges, not a later live GPIO sample. Task-context getter only. */
typedef struct {
    UW timestamp_us, edge_bits;
    W count_before; /* normalised vehicle-forward sign */
    UW previous_phase, captured_phase, causes;
} EncoderCaptureFault;
BOOL encoder_capture_fault(unsigned wheel, EncoderCaptureFault *out);
#endif
