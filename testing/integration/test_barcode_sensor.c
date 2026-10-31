#include <assert.h>
#include <stdio.h>
#include "subsystem3/barcode_sensor.h"

static int level(int raw, int white, int black)
{
    return (raw - white) * 1000 / (black - white);
}

int main(void)
{
    assert(!barcode_sensor_is_black(ROBOT_BARCODE_BLACK_LEVEL - 1, false));
    assert(barcode_sensor_is_black(ROBOT_BARCODE_BLACK_LEVEL, false));
    assert(barcode_sensor_is_black(ROBOT_BARCODE_WHITE_LEVEL + 1, true));
    assert(!barcode_sensor_is_black(ROBOT_BARCODE_WHITE_LEVEL, true));
    for (int n = ROBOT_BARCODE_WHITE_LEVEL + 1; n < ROBOT_BARCODE_BLACK_LEVEL; ++n) {
        assert(!barcode_sensor_is_black(n, false));
        assert(barcode_sensor_is_black(n, true));
    }
    assert(!barcode_sensor_is_black(-1000, true));
    assert(barcode_sensor_is_black(2000, false));

    /* Actual weak peak from the logs never crossed the old black=600 level. */
    int weak_black = level(1964, 210, 3300);
    assert(weak_black < 600 && barcode_sensor_is_black(weak_black, false));
    /* A blurred white gap should clear sooner than the old white=400 level. */
    int weak_white = level(1700, 210, 3300);
    assert(weak_white > 400 && !barcode_sensor_is_black(weak_white, true));

    /* Calibrated levels also work with sensors having inverted ADC polarity. */
    assert(barcode_sensor_is_black(level(1546, 3300, 210), false));
    assert(!barcode_sensor_is_black(level(1810, 3300, 210), true));

    bool black = false;
    const int white_noise[] = {155, 230, 199, 310, 175, 365, 180, 260};
    for (unsigned i = 0; i < sizeof(white_noise) / sizeof(white_noise[0]); ++i) {
        black = barcode_sensor_is_black(level(white_noise[i], 210, 3300), black);
        assert(!black);
    }
    black = barcode_sensor_is_black(weak_black, black);
    assert(black);
    assert(barcode_sensor_is_black(ROBOT_BARCODE_WHITE_LEVEL + 1, black));
    assert(!barcode_sensor_is_black(weak_white, black));
    puts("Barcode sensor tests passed (sensitivity, hysteresis, weak peaks/gaps, noise, polarity).");
}
