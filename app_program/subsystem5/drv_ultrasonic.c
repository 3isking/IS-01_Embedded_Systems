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
 *	Timing uses the RP2040 free-running 1 us hardware timer (TIMERAWL).
 *
 *	Two ways to capture Echo (S5_ECHO_IRQ in subsystem5.h):
 *	  1 (default)  Week 6 design / NFR5: a GPIO edge interrupt timestamps
 *	               the rising and falling edge (bounded ISR, no loops) and
 *	               sets an event flag (Eecho).  us_task SLEEPS until then,
 *	               so lower-priority tasks run during the echo.
 *	  0            polled: us_task busy-waits for the edges (old version).
 *
 *	GPIO interrupt notes (RP2040 datasheet 2.19.6):
 *	  - ALL GPIO pins share one interrupt, IO_IRQ_BANK0 (= 13).  This ISR
 *	    reads and clears ONLY the Echo pin's bits, and enables them with
 *	    the atomic SET/CLR register aliases, so other pins are not touched.
 *	  - But only ONE handler can be registered for interrupt 13.  If another
 *	    subsystem (e.g. encoders) also needs GPIO interrupts, the team needs
 *	    one shared dispatcher -- record it in TEAM.md section 3.
 *	  - NVIC enable and the PROCn_INTE routing are per core: both are set
 *	    for the core that runs us_init().  The ISR only sets an event flag,
 *	    so us_task may later run on either core.
 */

#include "subsystem5.h"
#include "drv_ultrasonic.h"
#include "../gpio_irq.h"
#include "../subsystem2/drv_encoder.h"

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
		/* spin -- only used for the 2 + 12 us trigger pulse */
	}
}

LOCAL UW us_to_mm(UW pulse)
{
	return (pulse * 1715UL + 5000UL) / 10000UL;
}

/* =====================================================================
 *  Interrupt capture
 * ===================================================================== */
#if S5_ECHO_IRQ

#define INTNO_IO_BANK0		13			/* IO_IRQ_BANK0 */
#define ECHO_INTPRI		2			/* same level as the physical timer */
#define IO_INTR(n)		(IO_BANK0_BASE + 0x0F0 + 4 * ((n) / 8))
#define IO_PROC0_INTE(n)	(IO_BANK0_BASE + 0x100 + 4 * ((n) / 8))
#define IO_PROC0_INTS(n)	(IO_BANK0_BASE + 0x120 + 4 * ((n) / 8))
#define IO_PROC1_INTE(n)	(IO_BANK0_BASE + 0x130 + 4 * ((n) / 8))
#define IO_PROC1_INTS(n)	(IO_BANK0_BASE + 0x150 + 4 * ((n) / 8))
#define ATOMIC_SET		0x2000			/* register alias: OR  */
#define ATOMIC_CLR		0x3000			/* register alias: AND NOT */
#define EDGE_LOW(n)		(1UL << (4 * ((n) % 8) + 2))
#define EDGE_HIGH(n)		(1UL << (4 * ((n) % 8) + 3))
#define ECHO_EDGES		(EDGE_LOW(S5_US_ECHO_PIN) | EDGE_HIGH(S5_US_ECHO_PIN))
#define EECHO_DONE		0x0001			/* flg_eecho bit */

LOCAL ID		flg_eecho;
LOCAL BOOL		irq_ready;		/* all of echo_irq_init() succeeded */
LOCAL UW		ints_reg;		/* PROCn_INTS of the routed core */
LOCAL volatile BOOL	echo_armed;
LOCAL volatile UW	echo_t_rise;
LOCAL volatile UW	echo_t_fall;
LOCAL volatile BOOL	echo_rose;
LOCAL volatile BOOL	echo_bad;
EXPORT volatile UW	s5_echo_irqs;		/* interrupt count (test) */

/* ISR: bounded -- timestamp, clear our bits, maybe set a flag.  No loops. */
LOCAL void echo_isr(UINT intno)
{
	UW now = us_time_us();
	UW st  = in_w(ints_reg) & ECHO_EDGES;

	(void)intno;
	if (st == 0) {
		return;				/* another pin's interrupt */
	}
	out_w(IO_INTR(S5_US_ECHO_PIN), st);	/* write 1 = clear our edges */
	s5_echo_irqs++;
	if (!echo_armed) {
		return;				/* stray edge between pings */
	}
	/* Both latched edges have no recoverable pulse width: assigning
	   'now' to both used to turn delayed IRQs/noise into a 0 us / 1 cm
	   obstacle.  Repeated or out-of-order edges are ambiguous too.
	   Reject, never turn an invalid capture into CLEAR or a distance. */
	if (st == ECHO_EDGES ||
	    ((st & EDGE_HIGH(S5_US_ECHO_PIN)) && echo_rose) ||
	    ((st & EDGE_LOW(S5_US_ECHO_PIN)) && !echo_rose)) {
		echo_bad = TRUE;
		echo_armed = FALSE;
		tk_set_flg(flg_eecho, EECHO_DONE);
		return;
	}
	if (st & EDGE_HIGH(S5_US_ECHO_PIN)) {
		echo_t_rise = now;
		echo_rose = TRUE;
	}
	if (st & EDGE_LOW(S5_US_ECHO_PIN)) {
		echo_t_fall = now;
		echo_armed = FALSE;
		tk_set_flg(flg_eecho, EECHO_DONE);
	}
}

LOCAL ER echo_irq_init(void)
{
	T_CFLG	cflg = {0};
	ER	er;
	UW	core = in_w(SIO_CPUID_ADDR);	/* 0 or 1: the core running us */

	if (flg_eecho <= 0) {			/* create once, even on retry */
		cflg.flgatr = TA_TFIFO | TA_WSGL;
		er = tk_cre_flg(&cflg);
		if (er < E_OK) {
			return er;			/* flg_eecho stays 0: retry later */
		}
		flg_eecho = er;
	}

	er = app_gpio_irq_register(echo_isr);
	if (er < E_OK) {
		return er;
	}

	out_w(IO_INTR(S5_US_ECHO_PIN), ECHO_EDGES);	/* drop stale edges */
	if (core == 0) {
		ints_reg = IO_PROC0_INTS(S5_US_ECHO_PIN);
		out_w(IO_PROC0_INTE(S5_US_ECHO_PIN) + ATOMIC_SET, ECHO_EDGES);
	} else {
		ints_reg = IO_PROC1_INTS(S5_US_ECHO_PIN);
		out_w(IO_PROC1_INTE(S5_US_ECHO_PIN) + ATOMIC_SET, ECHO_EDGES);
	}
	EnableInt(INTNO_IO_BANK0, ECHO_INTPRI);		/* this core's NVIC */
	irq_ready = TRUE;
	return E_OK;
}
#endif /* S5_ECHO_IRQ */

/* =====================================================================
 *  Public driver API
 * ===================================================================== */
EXPORT ER us_init(void)
{
	UW t0;
	INT i;
	BOOL ticking = FALSE;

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
			ticking = TRUE;
			break;
		}
	}
	if (!ticking) {
		return US_ERR_TIMER;
	}
#if S5_ECHO_IRQ
	if (!irq_ready) {
		ER er = echo_irq_init();
		if (er < E_OK) return er;
	}
#endif
	/* Same core/serialised startup, shared handler: do not replace Echo ISR. */
	return encoder_init();
}

LOCAL void send_trigger(void)
{
	UINT intsts;

	/* Prevent USB/WiFi/tick preemption stretching a 12 us trigger into
	   milliseconds. Mask this core only for the short pulse, NEVER for
	   the echo wait; motor control and the other core remain independent. */
	DI(intsts);
	gpio_set_val(S5_US_TRIG_PIN, 0);
	us_delay_us(2);
	gpio_set_val(S5_US_TRIG_PIN, 1);
	us_delay_us(12);			/* >= 10 us, with margin */
	gpio_set_val(S5_US_TRIG_PIN, 0);
	EI(intsts);
}

EXPORT ER us_measure(US_READING *out)
{
	UW t_trig, t_rise, t_fall, pulse;

	/* Echo must be idle LOW, otherwise the last ping is still running */
	if (gpio_get_val(S5_US_ECHO_PIN) != 0) {
		return US_ERR_BUSY;
	}

#if S5_ECHO_IRQ
	{
		UINT	ptn;
		TMO	tmo = (TMO)((S5_US_RISE_TIMEOUT_US + US_MAX_PULSE_US) / 1000 + 2);

		echo_armed = FALSE;
		tk_clr_flg(flg_eecho, ~EECHO_DONE);
		out_w(IO_INTR(S5_US_ECHO_PIN), ECHO_EDGES); /* discard stale edges */
		echo_rose  = FALSE;
		echo_bad   = FALSE;
		echo_armed = TRUE;
		t_trig = us_time_us();
		send_trigger();

		/* sleep until the falling edge, or time out */
		if (tk_wai_flg(flg_eecho, EECHO_DONE, TWF_ORW | TWF_CLR,
			       &ptn, tmo) < E_OK) {
			echo_armed = FALSE;
			return echo_rose ? US_ERR_NO_FALL : US_ERR_NO_RISE;
		}
		if (echo_bad) {
			return US_ERR_GLITCH;
		}
		t_rise = echo_t_rise;
		t_fall = echo_t_fall;
		if (out != NULL) {
			out->rise_us = (UW)(t_rise - t_trig);
		}
		if ((UW)(t_rise - t_trig) > S5_US_RISE_TIMEOUT_US) {
			return US_ERR_NO_RISE;
		}
	}
#else
	send_trigger();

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
#endif

	pulse = (UW)(t_fall - t_rise);
	if (out != NULL) {
		out->rise_us = (UW)(t_rise - t_trig);
	}
	/* The HC-SR04 is specified from 2 cm. Sub-minimum pulses are not
	   trustworthy distances, but MUST NOT authorize motion either. Keep
	   their raw width for diagnostics; normal BAD/freshness rules stop
	   the car if they persist. Real in-range close echoes remain BLOCKED. */
	if (pulse < (S5_US_MIN_RANGE_MM * 10000UL + 1714UL) / 1715UL) {
		if (out != NULL) {
			out->pulse_us = pulse;
			out->dist_mm = us_to_mm(pulse);
		}
		return US_ERR_GLITCH;
	}
	if (pulse > US_MAX_PULSE_US) {
		return US_ERR_NO_FALL;
	}
	if (out != NULL) {
		out->pulse_us = pulse;
		out->dist_mm  = us_to_mm(pulse);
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
	case US_ERR_GLITCH:	return "ambiguous echo edges / sub-minimum pulse - check noise or IRQ latency";
	default:		return "?";
	}
}
