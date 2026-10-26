#include "subsystem3.h"
#include "line_sensors.h"

EXPORT ER subsystem3_init(void) { return line_sensors_prepare(); }
EXPORT ER subsystem3_start(void)
{
    ID tid = app_start_task(line_sensors_task, S3_PRI_SENSOR, TP_PRC1, "line_sensors");
    return tid < E_OK ? tid : E_OK;
}
