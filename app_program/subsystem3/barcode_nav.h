#ifndef BARCODE_NAV_H
#define BARCODE_NAV_H
#include "barcode_sensor.h"
#include "code39.h"

_Static_assert(ROBOT_ROUTE_WHITE_LEVEL >= 0 && ROBOT_ROUTE_WHITE_LEVEL < ROBOT_ROUTE_BLACK_LEVEL &&
               ROBOT_ROUTE_BLACK_LEVEL <= 1000, "Invalid barcode route thresholds");

/* Feed the proven framing/width checks a virtual clock driven by wheel
 * travel, not wall time. With the current wheels 500 units per summed count
 * makes the minimum narrow width (15000 units) about 1 mm. Only advance on
 * forward travel; pauses and pivots must not manufacture bars or quiet zones. */
#define BARCODE_NAV_UNITS_PER_COUNT 500u

typedef struct {
    Code39 frame;
    uint32_t position, sample_us, moved_us;
    int32_t left, right;
    bool tracking, black;
} BarcodeNav;

static inline char barcode_nav_sample(BarcodeNav *scan, const BarcodeThresholds *thresholds,
                                     uint16_t raw, uint32_t us, bool valid,
                                     int32_t left, int32_t right)
{
    if (!valid) {
        scan->tracking = false;
        return 0;
    }
    int32_t dl = (int32_t)((uint32_t)left - (uint32_t)scan->left);
    int32_t dr = (int32_t)((uint32_t)right - (uint32_t)scan->right);
    scan->left = left;
    scan->right = right;
    if (scan->tracking && (dl < 0 || dr < 0 ||
        (uint32_t)dl + (uint32_t)dr > 20000u / BARCODE_NAV_UNITS_PER_COUNT)) {
        scan->tracking = false;
        return 0;
    }
    if (!scan->tracking || us - scan->sample_us > 20000u ||
        us - scan->moved_us >= ROBOT_ROUTE_SCAN_PAUSE_US) {
        code39_reset(&scan->frame);
        scan->tracking = true;
        scan->position = 0;
        scan->sample_us = scan->moved_us = us;
        scan->black = barcode_sensor_raw_is_black(raw, thresholds, false);
        (void)code39_sample(&scan->frame, scan->black, 0);
        return 0;
    }
    scan->sample_us = us;
    if (!dl && !dr) return 0;
    scan->moved_us = us;
    scan->position += ((uint32_t)dl + (uint32_t)dr) * BARCODE_NAV_UNITS_PER_COUNT;
    scan->black = barcode_sensor_raw_is_black(raw, thresholds, scan->black);
    if (code39_sample(&scan->frame, scan->black, scan->position) && scan->frame.length == 1)
        return scan->frame.text[0];
    return 0;
}
#endif
