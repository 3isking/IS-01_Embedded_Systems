#ifndef FAULT_RESTART_H
#define FAULT_RESTART_H
#include <stdbool.h>

/* Normal motor owner task only. Not used by standalone diagnostic tasks.
 * GP21 is active-low to GND with an internal pull-up.
 *
 * fault_stopped: latched FAULT_STOP with zero duties and no scan in progress.
 * moving: motors were commanded this cycle (fault-free driving). */
void fault_restart_init(void);
void fault_restart_poll(bool fault_stopped, bool moving);
#endif
