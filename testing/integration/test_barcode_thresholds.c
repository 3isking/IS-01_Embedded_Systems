#include <assert.h>
#include <stdio.h>
#include "../../app_program/subsystem3/barcode_sensor.h"

static void check(unsigned raw, unsigned white, unsigned black)
{
    BarcodeThresholds t = barcode_sensor_thresholds((uint16_t)white, (uint16_t)black);
    int level = ((int)raw - (int)white) * 1000 / ((int)black - (int)white);
    for (unsigned previous = 0; previous < 2; ++previous)
        assert(barcode_sensor_raw_is_black((uint16_t)raw, &t, previous) ==
               barcode_sensor_is_black(level, previous));
}
int main(void)
{
    /* Every contrast, both polarities, around both exact ADC boundaries. */
    for (unsigned contrast = 1; contrast <= 4095; ++contrast) {
        for (unsigned polarity = 0; polarity < 2; ++polarity) {
            unsigned white = polarity ? contrast : 0;
            unsigned black = polarity ? 0 : contrast;
            BarcodeThresholds t = barcode_sensor_thresholds((uint16_t)white, (uint16_t)black);
            int boundaries[] = {t.black_delta, t.white_delta};
            for (unsigned i = 0; i < 2; ++i)
                for (int offset = -2; offset <= 2; ++offset) {
                    int raw = (int)white + t.direction * (boundaries[i] + offset);
                    if (raw >= 0 && raw <= 4095) check((unsigned)raw, white, black);
                }
        }
    }
    const unsigned calibrations[][2] = {{210,3300}, {3300,210}, {500,501},
        {501,500}, {0,4095}, {4095,0}, {1000,3000}, {3000,1000}};
    for (unsigned i = 0; i < sizeof(calibrations) / sizeof(calibrations[0]); ++i)
        for (unsigned raw = 0; raw <= 4095; ++raw)
            check(raw, calibrations[i][0], calibrations[i][1]);
    puts("Barcode threshold equivalence passed (all contrasts, polarities, truncation, ADC sweeps).");
    return 0;
}
