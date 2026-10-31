#ifndef BARCODE_SENSOR_H
#define BARCODE_SENSOR_H
#include <stdbool.h>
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
#endif
