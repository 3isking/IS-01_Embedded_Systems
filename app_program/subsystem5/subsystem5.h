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

/* Priorities follow the Week 6 task table (1 = most important; the kernel
   uses 1-4).  Proposed bands, one per Week 6 rank:
     P1 Motor 12-13 | P2 Line 14-15 | P3 Obstacle 16-17 (this subsystem)
     P4 Terrain 18 | P5 Barcode 19 | P6 WiFi 20-21
   The template's default bands in TEAM.md differ; the team agrees there. */
#define S5_PRI_MAIN	16		/* Week 6 rank P3: band 16-17 */
#define S5_PRI_US	16		/* us_task */
#define S5_PRI_BEEP	17		/* beep_task (beep.c): below us_task */

/* ---------------------------------------------------------------------
 *  BOARD: 1 = Cytron Maker Pi Pico (bench testing, now)
 *         0 = Cytron Robo Pico (team integration, Week 6 pin table)
 *  Changes the ultrasonic pins below and the buzzer pin in beep.c.
 * --------------------------------------------------------------------- */
#define S5_BOARD_MAKER_PI_PICO	0	/* integrated robot: Robo Pico GP6/GP7 */

/* ---------------------------------------------------------------------
 *  HC-SR04 pins.  Bench setup: Maker Pi Pico Grove 1 (GP0 / GP1).
 *    Grove white  (GP0) -> Trig      Grove yellow (GP1) -> Echo
 *    Grove red    (3V3) -> VCC       Grove black  (GND) -> GND
 *  Verified on the bench 2026-10-25 (yellow->Trig gave "no echo pulse").
 *  If you only get "no echo pulse", Trig/Echo are swapped: swap the
 *  two jumpers (or the two numbers below).
 *  GP0/GP1 cannot be used with CRASH_REPORT=1 or CONSOLE=uart.
 * --------------------------------------------------------------------- */
#if S5_BOARD_MAKER_PI_PICO
#define S5_US_TRIG_PIN		0	/* Grove 1 white */
#define S5_US_ECHO_PIN		1	/* Grove 1 yellow */
#else
#define S5_US_TRIG_PIN		6	/* Week 6 pin table */
#define S5_US_ECHO_PIN		7
#endif

#define S5_US_PERIOD_MS		100	/* ping interval, must be >= 60 */
#define S5_US_MAX_RANGE_MM	3000	/* longer = longer worst-case busy wait */
#define S5_US_RISE_TIMEOUT_US	5000	/* trigger -> Echo HIGH, normally ~0.5 ms */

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
#define S5_ST_CLEAR		1
#define S5_ST_BLOCKED		2
#define S5_ST_FAULT		3	/* sensor not answering: treat as STOP */

/* Decision thresholds.  S5_STOP_CM is a placeholder from FR7 (30 cm);
   the final value comes from A15 (speed x latency + braking distance). */
#define S5_STOP_CM		30	/* valid reading <= this -> BLOCKED */
#define S5_CLEAR_CM		35	/* hysteresis: must read > this ...  */
#define S5_CLEAR_COUNT		3	/* ... this many times in a row -> CLEAR */
#define S5_FAULT_MS		300	/* no valid reading this long -> FAULT */

/* Reason for the last reading (S5_RANGE.err) -- A13 fault cases */
#define S5_ERR_NONE		0	/* valid echo */
#define S5_ERR_NO_ECHO		1	/* Echo never rose: unplugged/no power/swapped */
#define S5_ERR_STUCK_HIGH	2	/* Echo high before trigger: stuck/short */
#define S5_ERR_OUT_OF_RANGE	3	/* echo longer than max range: nothing there */
#define S5_ERR_TIMER		4	/* 1 us timer not running */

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

/* Median filter: the decision uses the median of the last
   S5_MEDIAN_LEN valid readings (1 = off).  Removes single-echo spikes
   from soft/angled objects; costs up to one extra ping (100 ms) to BLOCK. */
#define S5_MEDIAN_LEN		3

/* Timing report for A15, printed every S5_TIMING_REPORT_MS */
#define S5_TIMING_REPORT_MS	5000

typedef struct {
	UW	pings;		/* measurements since boot */
	UW	meas_us_last;	/* duration of us_measure() incl. busy wait */
	UW	meas_us_max;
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

#endif /* SUBSYSTEM5_H */
