/*
 *	drv_servo.h
 *	Subsystem 5 -- SG90 scanning servo driver.
 *	Call only from the task that owns the servo (us_task, during a scan).
 *
 *	Pin and calibration values: s5_config.h (sections 1 and 6).
 *	Pins:
 *	  Maker Pi Pico (bench)  GP16 -- ESP-01 socket (GP15 is not reachable)
 *	                         = PWM slice 0, channel A
 *	  Robo Pico (team)       GP15 -- servo header, Week 6 pin table
 *	                         = PWM slice 7, channel B
 *	Neither is a motor slice (4, 5) or the buzzer slice (1 / 3).
 *	Wiring: orange = signal, red = 5 V (servo rail; 3V3 only for a weak
 *	bench test), brown = GND.  Tribunal 1: ~470 uF capacitor near the servo.
 */

#ifndef DRV_SERVO_H
#define DRV_SERVO_H

#include "subsystem5.h"

IMPORT ER	servo_init(void);		/* PWM setup, move to centre */
IMPORT ER	servo_set_deg(INT deg);		/* -60..+60, 0 = ahead */
IMPORT void	servo_off(void);		/* stop pulses (servo goes limp) */
IMPORT UW	servo_deg_to_us(INT deg);	/* pure maths, unit-tested */

#endif /* DRV_SERVO_H */
