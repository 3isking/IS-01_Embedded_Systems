#include "subsystem2.h"

EXPORT ER subsystem2_init(void)
{
    return motor_init() ? E_OK : E_SYS; /* establish zero outputs before any tasks */
}
EXPORT ER subsystem2_start(void)
{
    ID tid = app_start_task(motor_task, S2_PRI_MOTOR, TP_PRC2, "motor_task");
    return tid < E_OK ? tid : E_OK;
}
