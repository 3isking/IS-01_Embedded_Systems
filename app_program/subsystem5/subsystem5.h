/*
 *	subsystem5.h
 *	Subsystem 5 -- Obstacle Detection (HC-SR04 ultrasonic).
 *	Student ID: 2500338 (Buddy 5).
 *
 *	Put here only what OTHER subsystems may use (object IDs,
 *	message formats, priorities); keep everything else LOCAL in the .c.
 */

#ifndef SUBSYSTEM5_H
#define SUBSYSTEM5_H

#include "../app.h"
#include "s5_config.h"		/* ALL settings: pins, on/off, tuning */

#define S5_PRI_MAIN	S5_PRI_US	/* template name */

/* =====================================================================
 *  PUBLIC INTERFACE for other subsystems  (contract: INTERFACE.md)
 *  Subsystem 5 OWNS these objects and is the only writer.
 * ===================================================================== */

/* Distance code: 9 bits, centimetres (agreed at Tribunal 1, CR1) */
#define S5_DIST_BAD		0	/* no valid echo: NEVER treat as clear */
#define S5_DIST_NONE		511	/* nothing within max range: clear */
#define S5_DIST_MAX_CM		510

/* Obstacle state (also reflected in flg_obstacle bits) */
#define S5_ST_INIT		0	/* no decision yet: treat as not clear */
#define S5_ST_PIVOT             4       /* off-axis U-turn ping, NOT forward clearance */
#define S5_ST_CLEAR		1
#define S5_ST_BLOCKED		2
#define S5_ST_FAULT		3	/* sensor not answering: treat as STOP */

/* Reason for the last reading (S5_RANGE.err) -- A13 fault cases */
#define S5_ERR_NONE		0	/* valid echo */
#define S5_ERR_NO_ECHO		1	/* Echo never rose: unplugged/no power/swapped */
#define S5_ERR_STUCK_HIGH	2	/* Echo high before trigger: stuck/short */
#define S5_ERR_OUT_OF_RANGE	3	/* echo longer than max range: nothing there */
#define S5_ERR_TIMER		4	/* 1 us timer not running */
#define S5_ERR_GLITCH		5	/* ambiguous Echo capture: not a distance */

typedef struct {
	UH	dist_cm;	/* 9-bit code, median of last 3 valid readings */
	UB	state;		/* S5_ST_xxx */
	UB	err;		/* S5_ERR_xxx: reason for the last bad reading */
	UW	echo_us;	/* raw echo time, 0 if none */
	UW	t_ms;		/* tk_get_tim() low word when measured */
} S5_RANGE;

/* IF-S5-01  event flag, owned by S5.  Exactly one bit is set at a time
   (after the first decision).  Users wait or poll (tk_ref_flg) on it and
   must NOT clear it: never use TWF_CLR / TWF_BITCLR, never tk_clr_flg. */
#define S5_FLG_CLEAR		0x0001
#define S5_FLG_BLOCKED		0x0002
#define S5_FLG_FAULT		0x0004
#define S5_FLG_ALL		(S5_FLG_CLEAR | S5_FLG_BLOCKED | S5_FLG_FAULT)
#define S5_FLG_STOP		(S5_FLG_BLOCKED | S5_FLG_FAULT)	/* motion must stop */
IMPORT ID	flg_obstacle;

/* IF-S5-02  copy of the latest reading (copied under S5's mutex, bounded
   wait).  Returns E_OK, or an error code if the copy timed out. */
IMPORT ER	s5_get_range(S5_RANGE *out);

/* Age of a reading in ms (now - t_ms); use it to reject stale data */
IMPORT UW	s5_range_age_ms(const S5_RANGE *r);

/* Latest reading (written only by us_task) */
IMPORT volatile UW	s5_last_mm;
IMPORT volatile UW	s5_ok_count;
IMPORT volatile UW	s5_err_count;

/* =====================================================================
 *  Private to subsystem 5
 * ===================================================================== */

typedef struct {
	UW	pings;		/* measurements since boot */
	UW	meas_us_last;	/* duration of us_measure() incl. busy wait */
	UW	meas_us_max;	/* incl. "out of range" timeouts (10 ms tick) */
	UW	meas_valid_us_max; /* real echoes only: what delays a detection */
	UW	period_ms_max;	/* time between two measurement starts */
	UW	valid_gap_ms_max; /* longest time with no valid reading */
	UW	decide_us_max;	/* measurement end -> data + flag published */
} S5_TIMING;
IMPORT S5_TIMING s5_timing;	/* written only by us_task */

IMPORT ID	mtx_s5_range;
IMPORT void	us_task(INT stacd, void *exinf);
IMPORT UH	s5_dist_code(ER er, UW dist_mm);
IMPORT UB	s5_err_code(ER er);
IMPORT UH	s5_median(const UH *v, UW n);
IMPORT UW	s5_stop_latency_ms(void);
IMPORT UW	s5_stop_cm_needed(void);
IMPORT volatile BOOL s5_ready;		/* us_task finished starting up */

#endif /* SUBSYSTEM5_H */
