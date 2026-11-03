/*
 *	subsystem5.c
 *	Subsystem 5 -- Obstacle Detection: creates its objects and starts
 *	its task.
 *
 *	us_task (task_ultrasonic.c) owns the HC-SR04 Trig/Echo pins.
 *	Public objects (contract in INTERFACE.md):
 *	  flg_obstacle   IF-S5-01  CLEAR / BLOCKED / FAULT bits
 *	  s5_get_range   IF-S5-02  latest distance, state, timestamp
 *	Optional: beep.c (buzzer), started by us_task when S5_BEEP is 1.
 *	Record every pin, task, object and interface in TEAM.md.
 */

#include "subsystem5.h"
#include "../subsystem1/diagnostics.h"

EXPORT ID	flg_obstacle;	/* IF-S5-01 */
EXPORT ID	mtx_s5_range;	/* protects the IF-S5-02 copy */

EXPORT ER subsystem5_init(void)
{
	T_CFLG	cflg = {0};
	T_CMTX	cmtx = {0};
	ER er = diagnostics_init();
	if (er < E_OK) return er;

	/* Event flag: several subsystems may wait on it at once */
	cflg.flgatr  = TA_TFIFO | TA_WMUL;
	cflg.iflgptn = 0;		/* no decision yet = not clear */
	flg_obstacle = tk_cre_flg(&cflg);
	if (flg_obstacle < E_OK) {
		return flg_obstacle;
	}

	/* Mutex with priority inheritance: Motor Control (high priority)
	   may read while us_task (lower) holds it */
	cmtx.mtxatr = TA_TFIFO | TA_INHERIT;
	mtx_s5_range = tk_cre_mtx(&cmtx);
	return (mtx_s5_range < E_OK) ? mtx_s5_range : E_OK;
}

EXPORT ER subsystem5_start(void)
{
	/* Echo interrupt routing and NVIC enable are per-core. Keep the owner
	 * on processor 1 (physical core 0) throughout initialization: kernel
	 * calls inside us_init() may reschedule, so an unpinned task could
	 * sample CPUID on one core and enable the NVIC on the other.
	 * Motor control owns processor 2; single-core builds ignore affinity. */
	ER er = diagnostics_start();
	if (er < E_OK) return er;
	ID tid = app_start_task(us_task, S5_PRI_US, TP_PRC1, "us_task");
	return (tid < E_OK) ? tid : E_OK;
}
