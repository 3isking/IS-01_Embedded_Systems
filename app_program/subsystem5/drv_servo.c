/*
 *	drv_servo.c
 *	Subsystem 5 -- SG90 servo using one PWM channel at 50 Hz.
 *
 *	How a hobby servo is driven
 *	  One pulse every 20 ms (50 Hz).  The pulse WIDTH sets the angle:
 *	  ~500 us = one end, 1500 us = centre, ~2500 us = other end.
 *
 *	PWM maths (clk_sys = 125 MHz, from cpu_clock.c)
 *	  125 MHz / 50 Hz = 2 500 000 counts -- too big for the 16-bit counter,
 *	  so the clock is divided first:
 *	    divider = 125        -> counter ticks at 1 MHz (1 tick = 1 us)
 *	    wrap    = 20000 - 1  -> period 20 ms = 50 Hz
 *	    cc      = pulse in us (1500 -> 1.5 ms)
 *	  DIV is 8.4 fixed point (integer in bits 11:4), so (125 << 4) is
 *	  written.  libbsp has no divider function, so the register is
 *	  written directly.  pwm_set_cc() picks channel A/B from the pin.
 *
 *	PWM block reset: released here if needed, never asserted (asserting
 *	it would also stop Motor Control's PWM).  Same as beep.c.
 */

#include "subsystem5.h"
#include "drv_servo.h"

#define SERVO_SLICE	((S5_SERVO_PIN >> 1) & 7)
_Static_assert(SERVO_SLICE != 4 && SERVO_SLICE != 5,
               "Scan servo must not share motor PWM slices (GP8..GP11)");
#define SERVO_DIV_INT	125				/* 125 MHz -> 1 MHz */
#define SERVO_WRAP	(20000 - 1)			/* 20 ms period */
#define PWM_DIV_REG(s)	(PWM_BASE + PWM_CHx_DIV + (s) * 0x14)

LOCAL BOOL servo_ready;

EXPORT UW servo_deg_to_us(INT deg)
{
	INT us;

	if (deg < S5_SERVO_DEG_MIN) {
		deg = S5_SERVO_DEG_MIN;
	}
	if (deg > S5_SERVO_DEG_MAX) {
		deg = S5_SERVO_DEG_MAX;
	}
#if S5_SERVO_REVERSED
	deg = -deg;
#endif
	us = S5_SERVO_US_CENTER + deg * S5_SERVO_US_PER_DEG;
	if (us < S5_SERVO_US_MIN) {
		us = S5_SERVO_US_MIN;
	}
	if (us > S5_SERVO_US_MAX) {
		us = S5_SERVO_US_MAX;
	}
	return (UW)us;
}

EXPORT ER servo_init(void)
{
	ER er;

	if ((in_w(RESETS_RESET) & RESETS_RESET_PWM) != 0) {
		out_w(RESETS_RESET + 0x3000u, RESETS_RESET_PWM); /* atomic release */
		while ((in_w(RESETS_RESET_DONE) & RESETS_RESET_PWM) == 0) {
			/* wait until the PWM block is out of reset */
		}
	}
	er = pwm_set_pin(S5_SERVO_PIN);
	if (er < E_OK) {
		return er;
	}
	out_w(PWM_DIV_REG(SERVO_SLICE), SERVO_DIV_INT << 4);
	pwm_set_wrap(S5_SERVO_PIN, SERVO_WRAP);
	pwm_set_cc(S5_SERVO_PIN, servo_deg_to_us(0));	/* centre */
	er = pwm_set_enabled(S5_SERVO_PIN, TRUE);
	if (er < E_OK) {
		return er;
	}
	servo_ready = TRUE;
	tk_dly_tsk(S5_SERVO_FIRST_MS);			/* reach the centre */
	return E_OK;
}

EXPORT ER servo_set_deg(INT deg)
{
	if (!servo_ready) {
		return E_OBJ;
	}
	/* The caller waits S5_SERVO_SETTLE_MS before pinging: a ping during
	   the move reads the wrong bearing (A15). */
	return pwm_set_cc(S5_SERVO_PIN, servo_deg_to_us(deg));
}

EXPORT void servo_off(void)
{
	if (servo_ready) {
		pwm_set_cc(S5_SERVO_PIN, 0);		/* no pulses: servo limp */
	}
}
