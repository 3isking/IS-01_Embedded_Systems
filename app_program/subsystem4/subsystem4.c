/* Subsystem 4: terrain task lifecycle. No shared kernel objects yet. */
#include "subsystem4.h"

EXPORT ER subsystem4_init(void)
{
    return E_OK;
}

EXPORT ER subsystem4_start(void)
{
    /* Only this task accesses I2C1. It may run on either core. */
    ID tid = app_start_task(terrain_task, S4_PRI_TERRAIN, 0, "terrain_task");
    return (tid < E_OK) ? tid : E_OK;
}
