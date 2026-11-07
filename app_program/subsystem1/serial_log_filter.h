#ifndef SERIAL_LOG_FILTER_H
#define SERIAL_LOG_FILTER_H

/* Serial-only movement debugging. Keep unknown/kernel messages so a panic or
 * startup failure is never hidden. MQTT still receives the unfiltered log.
 * Records are length-delimited, not necessarily NUL terminated. */
static inline int movement_serial_log_allowed(const unsigned char *buf, int size)
{
    static const char *const quiet[] = {
        "IMU", "RAMP:", "BC:", "BARCODE:", "wifi:", "mqtt:",
        "TIMING us:", "OUTPUT:", "FIRMWARE:", "beep:",
        "ultrasonic:", "ODO:"
    };
    int i, j;
    for (i = 0; i < (int)(sizeof(quiet) / sizeof(quiet[0])); ++i) {
        for (j = 0; j < size && quiet[i][j] && buf[j] == (unsigned char)quiet[i][j]; ++j) {}
        if (!quiet[i][j]) return 0;
    }
    return 1;
}

#endif
