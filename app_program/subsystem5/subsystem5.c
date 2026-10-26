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

EXPORT ID	flg_obstacle;	/* IF-S5-01 */
EXPORT ID	mtx_s5_range;	/* protects the IF-S5-02 copy */

EXPORT ER subsystem5_init(void)
{
	T_CFLG	cflg = {0};
	T_CMTX	cmtx = {0};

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
	/* Any core */
	ID tid = app_start_task(us_task, S5_PRI_US, 0, "us_task");
	return (tid < E_OK) ? tid : E_OK;
}
