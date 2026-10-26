#ifndef LINE_SENSORS_H
#define LINE_SENSORS_H

#include <stdint.h>
#include "../app.h"

#define LINE_SENSORS_STEER_LEFT_INST	0x04u
#define LINE_SENSORS_STEER_RIGHT_INST	0xF4u

IMPORT ER	line_sensors_prepare(void);
IMPORT void	line_sensors_task(INT stacd, void *exinf);

/* Call from a task. Returns zero, one, or two pending steering instructions. */
IMPORT ER	line_sensors_get_instructions(uint8_t instructions[2], UINT *count);

#endif
