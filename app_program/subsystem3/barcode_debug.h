#ifndef BARCODE_DEBUG_H
#define BARCODE_DEBUG_H
#include <stdint.h>

/* Copied into a bounded, nonblocking telemetry queue. No console I/O in the
 * acquisition loop. STATUS min/max and ADC errors cover one reporting window.
 * Decoded frames are reported by barcode_decode.h, not here. */
typedef enum { BARCODE_DEBUG_STATUS, BARCODE_DEBUG_EDGE } BarcodeDebugKind;
typedef struct {
    uint32_t time_us, width_us, max_gap_us, edges;
    int32_t level; /* normalised 0=white, 1000=black; intentionally not clamped */
    uint16_t raw, min_raw, max_raw, white, black, samples, adc_errors;
    uint8_t kind, black_now, adc_ok, enabled;
} BarcodeDebug;
#endif
