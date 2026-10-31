/*
 *	drv_ultrasonic.h
 *	Subsystem 5 -- HC-SR04 ultrasonic ranging driver (Trig/Echo,
 *	interrupt capture by default, see S5_ECHO_IRQ).
 *
 *	Call these ONLY from the owning task (us_task in task_ultrasonic.c).
 *	Pins and limits are set in subsystem5.h.
 */

#ifndef DRV_ULTRASONIC_H
#define DRV_ULTRASONIC_H

#include "subsystem5.h"

/* Result codes of us_measure() (all < E_OK are errors) */
#define US_OK		E_OK
#define US_ERR_BUSY	(-1001)	/* Echo was still HIGH before the trigger */
#define US_ERR_NO_RISE	(-1002)	/* Echo never went HIGH: no sensor / no power / pins swapped */
#define US_ERR_NO_FALL	(-1003)	/* Echo stayed HIGH past max range: nothing in range */
#define US_ERR_TIMER	(-1004)	/* RP2040 1 us timer is not counting */
#define US_ERR_GLITCH	(-1005)	/* ambiguous Echo edges / zero-width pulse */

typedef struct {
	UW	pulse_us;	/* Echo HIGH time in microseconds */
	UW	rise_us;	/* captured trigger-to-rise delay (diagnostic) */
	UW	dist_mm;	/* distance in millimetres */
} US_READING;

IMPORT ER	us_init(void);
IMPORT ER	us_measure(US_READING *out);
IMPORT UW	us_time_us(void);
IMPORT const char *us_err_str(ER er);
#if S5_ECHO_IRQ
IMPORT volatile UW s5_echo_irqs;	/* Echo interrupts seen (test) */
#endif

#endif /* DRV_ULTRASONIC_H */
