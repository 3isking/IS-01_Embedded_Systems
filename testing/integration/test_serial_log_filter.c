#include <assert.h>
#include "../../app_program/subsystem1/serial_log_filter.h"

int main(void)
{
    static const char *const keep[] = {
        "NAV:", "MOTOR:", "ENCODER:", "ENCODER CAL:",
        "scan:", "WIDTH:", "LINE:", "DRIVE:",
        "WARNING:", "ROBOT:", "DIAG:", "MOTION TEST:", "PANIC"
    };
    static const char *const quiet[] = {
        "IMU RAW:", "IMU BUS:", "IMU:", "RAMP:", "BC:", "BARCODE:",
        "wifi:", "mqtt:", "TIMING us:", "OUTPUT:", "FIRMWARE:", "beep:",
        "ultrasonic:", "ultrasonic: >>> CLEAR -> FAULT", "ODO:"
    };
    unsigned i;
    for (i = 0; i < sizeof(keep) / sizeof(keep[0]); ++i) {
        int n = 0;
        while (keep[i][n]) ++n;
        assert(movement_serial_log_allowed((const unsigned char *)keep[i], n));
    }
    for (i = 0; i < sizeof(quiet) / sizeof(quiet[0]); ++i) {
        int n = 0;
        while (quiet[i][n]) ++n;
        assert(!movement_serial_log_allowed((const unsigned char *)quiet[i], n));
    }
    {   /* Short, non-NUL-terminated records must not be read past their end. */
        const unsigned char short_record[] = {'I', 'M'};
        assert(movement_serial_log_allowed(short_record, 2));
        assert(movement_serial_log_allowed(short_record, 0));
    }
    return 0;
}
