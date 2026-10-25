/*
 *	beep.c
 *	Subsystem 5 -- OPTIONAL buzzer feedback.  Everything for the beep is in
 *	this one file (driver + task + its event flag).
 *	  one beep   when an obstacle is detected   (-> BLOCKED)
 *	  two beeps  when it clears                 (BLOCKED -> CLEAR)
 *
 *	TO REMOVE THE BEEP: set S5_BEEP to 0 at the top of task_ultrasonic.c,
 *	then (optionally) delete this file.  Nothing else refers to it.
 *
 *	Pin follows S5_BOARD_MAKER_PI_PICO in subsystem5.h: Maker Pi Pico
 *	= GP18, Robo Pico = GP22.  The slide switch by the buzzer mutes it.
 *
 *	Tone: clk_sys = 125 MHz (cpu_clock.c), PWM divider 1:
 *	    wrap = 125 000 000 / BEEP_HZ - 1   (2.7 kHz -> 46 295, fits 16 bits)
 *	The PWM block is held in reset in this kernel config (USE_PTMR = 0), so
 *	it is released here -- only RELEASED, never asserted (asserting would
 *	also stop Motor Control's PWM on GP8-11).  GP18 = slice 1A:
 *	not a motor slice (4, 5) or the servo slice (7).
 */

#include "subsystem5.h"

#if S5_BOARD_MAKER_PI_PICO
#define BEEP_PIN	18		/* Maker Pi Pico REV1.2: "BUZZER GP18" */
#else
#define BEEP_PIN	22		/* Robo Pico buzzer */
#endif
#define BEEP_HZ		2700		/* piezo resonance: loudest */
#define BEEP_ON_MS	120
#define BEEP_GAP_MS	100
#define BEEP_PRI	S5_PRI_BEEP	/* below us_task */
#define BEEP_ONE	0x0001
#define BEEP_TWO	0x0002
#define BEEP_WRAP	(125000000UL / BEEP_HZ - 1)

LOCAL ID	flg_beep;

LOCAL ER buzzer_init(void)
{
	ER er;

	if ((in_w(RESETS_RESET) & RESETS_RESET_PWM) != 0) {
		clr_w(RESETS_RESET, RESETS_RESET_PWM);
		while ((in_w(RESETS_RESET_DONE) & RESETS_RESET_PWM) == 0) {
			/* wait until the PWM block is out of reset */
		}
	}
	er = pwm_set_pin(BEEP_PIN);
	if (er < E_OK) {
		return er;
	}
	pwm_set_wrap(BEEP_PIN, BEEP_WRAP);
	pwm_set_cc(BEEP_PIN, 0);			/* silent */
	return pwm_set_enabled(BEEP_PIN, TRUE);
}

LOCAL void beep_once(void)
{
	pwm_set_cc(BEEP_PIN, (BEEP_WRAP + 1) / 2);	/* 50 % duty: tone on */
	tk_dly_tsk(BEEP_ON_MS);
	pwm_set_cc(BEEP_PIN, 0);			/* tone off */
}

/* beep_task owns the buzzer.  us_task never waits for sound. */
LOCAL void beep_task(INT stacd, void *exinf)
{
	UINT	ptn;

	(void)stacd; (void)exinf;

	if (buzzer_init() < E_OK) {
		tm_printf((UB*)"beep: buzzer init failed on GP%d\n", BEEP_PIN);
		tk_slp_tsk(TMO_FEVR);
	}
	while (1) {
		if (tk_wai_flg(flg_beep, BEEP_ONE | BEEP_TWO,
			       TWF_ORW | TWF_CLR, &ptn, TMO_FEVR) < E_OK) {
			continue;
		}
		beep_once();
		if (ptn & BEEP_TWO) {
			tk_dly_tsk(BEEP_GAP_MS);
			beep_once();
		}
	}
}

/* Called once by us_task before its loop.  Creates the flag and the task. */
EXPORT ER s5_beep_start(void)
{
	T_CFLG	cflg = {0};
	ID	tid;

	cflg.flgatr  = TA_TFIFO | TA_WSGL;
	cflg.iflgptn = 0;
	flg_beep = tk_cre_flg(&cflg);
	if (flg_beep < E_OK) {
		return flg_beep;
	}
	tid = app_start_task(beep_task, BEEP_PRI, 0, "beep_task");
	return (tid < E_OK) ? tid : E_OK;
}

/* Request a pattern: 1 = one beep, 2 = two beeps.  Never blocks. */
EXPORT void s5_beep(INT n)
{
	if (flg_beep > 0) {
		tk_set_flg(flg_beep, (n >= 2) ? BEEP_TWO : BEEP_ONE);
	}
}
