#ifndef BARCODE_DEBUG_H
#define BARCODE_DEBUG_H
#include "code39.h"

/* Copied into a bounded, nonblocking telemetry queue. No console I/O in the
 * acquisition loop. STATUS min/max and ADC errors cover one reporting window. */
typedef enum { BARCODE_DEBUG_STATUS, BARCODE_DEBUG_EDGE, BARCODE_DEBUG_DECODER } BarcodeDebugKind;
typedef struct {
    uint32_t time_us, width_us, narrow_us, wide_us, max_gap_us, edges;
    int32_t level; /* normalised 0=white, 1000=black; intentionally not clamped */
    int32_t bias_us; /* fitted excess black / missing white duration */
    uint16_t raw, min_raw, max_raw, white, black, samples, adc_errors;
    uint8_t kind, black_now, adc_ok, enabled, active, count, length, event;
    char character;
    char text[CODE39_MAX_TEXT + 1];
} BarcodeDebug;
#endif
