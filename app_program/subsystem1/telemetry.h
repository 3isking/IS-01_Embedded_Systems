/*
 *	telemetry.h
 *	Telemetry (Buddy 1) -- PUBLIC interface for every subsystem.
 *
 *	Other subsystems include it as "../subsystem1/telemetry.h" and report
 *	through these functions. They never touch WiFi or MQTT: the kernel's
 *	WiFi task (mqtt_utk.c) publishes the data every 200 ms.
 *
 *	Rules: call from TASKS only (never an ISR or cyclic handler).
 *	None of these functions ever block.
 */

#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "../app.h"

/* Test stub: 1 = a task sends fake data, 0 = off.
   Set to 0 once real subsystems report through this file. */
#define TELEM_STUB	1

/* Who reported it */
enum { TELEM_SRC_MOTOR = 1, TELEM_SRC_ULTRA, TELEM_SRC_LINE,
       TELEM_SRC_BARCODE, TELEM_SRC_IMU, TELEM_SRC_NAV };

/* What happened */
enum { TELEM_EVT_OBSTACLE = 1, TELEM_EVT_CLEAR, TELEM_EVT_STALL,
       TELEM_EVT_BARCODE, TELEM_EVT_STATE, TELEM_EVT_HUMP };

IMPORT ER   telemetry_init(void);                  /* subsystem1_init() calls this once */

/* Events: things that happen once and must not be lost */
IMPORT void telem_log(UB src, UB evt, H value);

/* Status: latest values, overwritten each call */
IMPORT void telem_set_motor(H spd_l, H spd_r, W enc_l, W enc_r);   /* Buddy 2 */
IMPORT void telem_set_obstacle(H obs_mm);                          /* Buddy 5 */
IMPORT void telem_set_state(UB state);                             /* Navigation */

#if TELEM_STUB
IMPORT void telem_stub_task(INT stacd, void *exinf);   /* subsystem1_start() starts it */
#endif

#endif /* TELEMETRY_H */
