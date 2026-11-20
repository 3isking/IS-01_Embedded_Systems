#ifndef BARCODE_SENSOR_H
#define BARCODE_SENSOR_H
#include <stdbool.h>
#include <stdint.h>
#include "../robot_config.h"

_Static_assert(ROBOT_BARCODE_WHITE_LEVEL >= 0 &&
               ROBOT_BARCODE_WHITE_LEVEL < ROBOT_BARCODE_BLACK_LEVEL &&
               ROBOT_BARCODE_BLACK_LEVEL <= 1000,
               "Barcode hysteresis must satisfy 0 <= white < black <= 1000");

/* GP28 only. Caller supplies a calibrated level (0=white, 1000=black).
 * Keep the last state inside the hysteresis band; do not clamp outliers. */
static inline bool barcode_sensor_is_black(int level, bool previous_black)
{
    if (level >= ROBOT_BARCODE_BLACK_LEVEL) return true;
    if (level <= ROBOT_BARCODE_WHITE_LEVEL) return false;
    return previous_black;
}

/* Precompute exact integer-normalisation boundaries once per calibration.
 * For positive T: trunc(delta*1000/contrast) >= T iff delta >= ceil(T*C/1000).
 * <= W iff delta <= ceil((W+1)*C/1000)-1, including negative outliers.
 * Do not replace this with rounded ADC thresholds: that changes edge timing. */
typedef struct { int white, direction, black_delta, white_delta; } BarcodeThresholds;
static inline BarcodeThresholds barcode_thresholds_for_levels(uint16_t white, uint16_t black,
                                                              int enter, int leave)
{
    int contrast = (int)black - white;
    int direction = contrast < 0 ? -1 : 1;
    int magnitude = contrast * direction;
    return (BarcodeThresholds){white, direction,
        (enter * magnitude + 999) / 1000, ((leave + 1) * magnitude + 999) / 1000 - 1};
}
static inline BarcodeThresholds barcode_sensor_thresholds(uint16_t white, uint16_t black)
{
    return barcode_thresholds_for_levels(white, black, ROBOT_BARCODE_BLACK_LEVEL,
                                        ROBOT_BARCODE_WHITE_LEVEL);
}
/* Requires valid nonzero calibration, checked by the acquisition owner. */
static inline bool barcode_sensor_raw_is_black(uint16_t raw, const BarcodeThresholds *t,
                                               bool previous_black)
{
    int delta = ((int)raw - t->white) * t->direction;
    if (delta >= t->black_delta) return true;
    if (delta <= t->white_delta) return false;
    return previous_black;
}
#endif
