/*
 *	drv_ultrasonic.c
 *	Subsystem 5 -- HC-SR04 ultrasonic ranging driver.
 *
 *	How the HC-SR04 works
 *	  1. Pico drives Trig HIGH for >= 10 us.
 *	  2. Sensor sends 8 x 40 kHz pulses, then drives Echo HIGH.
 *	  3. Echo goes LOW when the reflection returns.
 *	     Echo HIGH time (us) * 0.1715 = distance (mm)   [343 m/s, there and back]
 *
 *	Timing uses the RP2040 free-running 1 us hardware timer (TIMERAWL),
 *	the same timer the WiFi driver uses for time_us_64().
 *
 *	Polled, not interrupt driven: the task busy-waits for the Echo pulse,
 *	bounded by S5_US_RISE_TIMEOUT_US + the max-range time.  Fine for bench
 *	bring-up; the IO_BANK0 GPIO interrupt is shared with the encoders, so
 *	moving to edge interrupts is a team decision (TEAM.md section 3).
 */

#include "subsystem5.h"
#include "drv_ultrasonic.h"

#if TM_CONSOLE_UART && (S5_US_TRIG_PIN <= 1 || S5_US_ECHO_PIN <= 1)
#error "Ultrasonic on Grove 1 (GP0/GP1) clashes with CRASH_REPORT=1 / CONSOLE=uart. Build without it, or move the sensor."
#endif

/* Echo time that corresponds to the max range: mm / 0.1715 */
#define US_MAX_PULSE_US	((S5_US_MAX_RANGE_MM * 10000UL) / 1715UL)

/* Free-running 1 MHz counter (wraps every ~71 min; unsigned maths handles it) */
EXPORT UW us_time_us(void)
{
	return in_w(TIMER_TIMERAWL);
}

LOCAL void us_delay_us(UW us)
{
	UW t0 = us_time_us();
	while ((UW)(us_time_us() - t0) < us) {
		/* spin */
	}
}

EXPORT ER us_init(void)
{
	UW t0;
	INT i;

	/* Trig: output, idle LOW */
	gpio_set_pin(S5_US_TRIG_PIN, GPIO_MODE_OUT);
	gpio_set_val(S5_US_TRIG_PIN, 0);

	/* Echo: input with pull-down, so a loose wire reads LOW, not floating */
	gpio_set_pin(S5_US_ECHO_PIN, GPIO_MODE_IN);
	clr_w(GPIO(S5_US_ECHO_PIN), GPIO_PUE);
	set_w(GPIO(S5_US_ECHO_PIN), GPIO_PDE);

	/* Sanity check: the 1 us timer must be running */
	t0 = us_time_us();
	for (i = 0; i < 100000; i++) {
		if (us_time_us() != t0) {
			return E_OK;
		}
	}
	return US_ERR_TIMER;
}

EXPORT ER us_measure(US_READING *out)
{
	UW t_trig, t_rise, t_fall, pulse;

	/* Echo must be idle LOW, otherwise the last ping is still running */
	if (gpio_get_val(S5_US_ECHO_PIN) != 0) {
		return US_ERR_BUSY;
	}

	/* 10 us trigger pulse (12 us for margin) */
	gpio_set_val(S5_US_TRIG_PIN, 0);
	us_delay_us(2);
	gpio_set_val(S5_US_TRIG_PIN, 1);
	us_delay_us(12);
	gpio_set_val(S5_US_TRIG_PIN, 0);

	/* Wait for Echo to rise */
	t_trig = us_time_us();
	while (gpio_get_val(S5_US_ECHO_PIN) == 0) {
		if ((UW)(us_time_us() - t_trig) > S5_US_RISE_TIMEOUT_US) {
			return US_ERR_NO_RISE;
		}
	}
	t_rise = us_time_us();

	/* Time the HIGH pulse */
	while (gpio_get_val(S5_US_ECHO_PIN) != 0) {
		if ((UW)(us_time_us() - t_rise) > US_MAX_PULSE_US) {
			return US_ERR_NO_FALL;
		}
	}
	t_fall = us_time_us();

	pulse = (UW)(t_fall - t_rise);
	if (out != NULL) {
		out->pulse_us = pulse;
		out->dist_mm  = (pulse * 1715UL + 5000UL) / 10000UL;
	}
	return US_OK;
}

EXPORT const char *us_err_str(ER er)
{
	switch (er) {
	case US_OK:		return "ok";
	case US_ERR_BUSY:	return "echo still high (ping overlap)";
	case US_ERR_NO_RISE:	return "no echo pulse - check power, wiring, Trig/Echo swap";
	case US_ERR_NO_FALL:	return "out of range";
	case US_ERR_TIMER:	return "1 us timer not running";
	default:		return "?";
	}
}
