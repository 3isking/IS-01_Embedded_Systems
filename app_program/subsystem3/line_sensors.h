#ifndef LINE_SENSORS_H
#define LINE_SENSORS_H
#include "../app.h"
IMPORT ER line_sensors_prepare(void);
IMPORT void line_sensors_task(INT stacd, void *exinf);
/* Timestamped observations go to RobotState; no ADC access from other tasks. */
#endif
