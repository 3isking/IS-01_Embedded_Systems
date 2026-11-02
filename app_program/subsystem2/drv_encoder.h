#ifndef DRV_ENCODER_H
#define DRV_ENCODER_H
#include "../app.h"

typedef struct {
    W left_count, right_count; /* normalised: positive = vehicle forward */
    UW left_invalid, right_invalid;
    BOOL valid; /* false before init or after any ambiguous transition */
} EncoderReading;

/* Initialise ONLY on core 0, via us_init after Echo registration. */
ER encoder_init(void);
void encoder_read(EncoderReading *out); /* coherent snapshot from either core */
#endif
