#include "subsystem1.h"
#include "telemetry.h"

EXPORT ER subsystem1_init(void) { return telemetry_init(); }
EXPORT ER subsystem1_start(void) { return E_OK; } /* no stub/fake telemetry task */
