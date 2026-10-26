/* Host tests only; never included in robot firmware. */
#ifndef TERRAIN_IO_FAKE_H
#define TERRAIN_IO_FAKE_H
#include "terrain_io.h"
void motor_test_reset(void);
void motor_test_start(uint32_t now_ms);
#endif
