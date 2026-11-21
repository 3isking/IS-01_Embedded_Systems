/* Exact-behaviour regression for the line classifier's clamped fast paths. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "robot_config.h"
#include "robot_model.h"

/* Original divide-then-clamp definition is the equivalence oracle. */
static uint8_t reference(const uint16_t raw[3], const uint16_t white[3],
                         const uint16_t black[3], int16_t *error)
{
    int value[2];
    *error = 0;
    for (unsigned i = 0; i < 2; ++i) {
        int contrast = (int)black[i] - white[i];
        if (raw[i] > 4095 || white[i] > 4095 || black[i] > 4095 ||
            (contrast > -ROBOT_MIN_IR_CONTRAST && contrast < ROBOT_MIN_IR_CONTRAST))
            return ROBOT_LINE_FAULT;
        value[i] = ((int)raw[i] - white[i]) * 1000 / contrast;
        if (value[i] < 0) value[i] = 0;
        if (value[i] > 1000) value[i] = 1000;
    }
    if (value[0] >= ROBOT_IR_JUNCTION_LEVEL && value[1] >= ROBOT_IR_JUNCTION_LEVEL)
        return ROBOT_LINE_AMBIGUOUS;
    *error = (int16_t)((value[1] >= 150 ? value[1] : 0) -
                       (value[0] >= 150 ? value[0] : 0));
    return ROBOT_LINE_FOUND;
}

static void check(const uint16_t raw[3], const uint16_t white[3],
                  const uint16_t black[3])
{
    int16_t actual_error = INT16_MAX, expected_error = INT16_MIN;
    uint8_t expected = reference(raw, white, black, &expected_error);
    assert(robot_line_classify(raw, white, black, &actual_error) == expected);
    assert(actual_error == expected_error);
}

static uint32_t random_state = 0x12345678u;
static uint16_t next_value(void)
{
    random_state = random_state * 1664525u + 1013904223u;
    return (uint16_t)(random_state >> 16);
}

int main(void)
{
    static const uint16_t calibration[][2] = {
        {0, 4095}, {4095, 0}, {1000, 3000}, {3000, 1000},
        {2047, 2048}, {2048, 2047}, {0, 1}, {4095, 4094},
        {1000, 1000}, {0, ROBOT_MIN_IR_CONTRAST},
        {ROBOT_MIN_IR_CONTRAST, 0}, {4096, 2000}, {2000, UINT16_MAX}
    };
    for (unsigned l = 0; l < sizeof(calibration) / sizeof(calibration[0]); ++l) {
        for (unsigned r = 0; r < sizeof(calibration) / sizeof(calibration[0]); ++r) {
            uint16_t white[3] = {calibration[l][0], calibration[r][0], UINT16_MAX};
            uint16_t black[3] = {calibration[l][1], calibration[r][1], UINT16_MAX};
            /* Every 12-bit ADC value, both polarities and independent sensors.
             * GP28 must remain ignored, even when its calibration is invalid. */
            for (unsigned raw = 0; raw <= 4095; ++raw) {
                uint16_t values[3] = {(uint16_t)raw, (uint16_t)((raw * 17u) % 4096u), UINT16_MAX};
                check(values, white, black);
            }
            const uint16_t invalid[] = {4096, UINT16_MAX};
            for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
                uint16_t values[3] = {invalid[i], 0, 0};
                check(values, white, black);
                values[0] = 0; values[1] = invalid[i];
                check(values, white, black);
            }
        }
    }
    /* Arbitrary calibration spans catch truncation/deadband boundary changes. */
    for (unsigned n = 0; n < 100000; ++n) {
        uint16_t raw[3], white[3], black[3];
        for (unsigned i = 0; i < 3; ++i) {
            raw[i] = next_value() & 4095u;
            white[i] = next_value() & 4095u;
            black[i] = next_value() & 4095u;
        }
        check(raw, white, black);
    }
    puts("Line classifier equivalence passed (full ADC sweeps, both polarities, truncation, faults).");
    return 0;
}
