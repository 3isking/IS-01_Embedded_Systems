/*
 *	scan.h
 *	Subsystem 5 -- obstacle scan with the servo (FR8, FR9).
 *
 *	Called ONLY from us_task (it owns the HC-SR04 and the servo), and ONLY
 *	while the car is stopped (Week 6 section 6.3, Tribunal 1: "scan only
 *	while stationary" -- the servo needs time to settle at each step).
 */

#ifndef SCAN_H
#define SCAN_H

#include "subsystem5.h"		/* settings: s5_config.h section 7 */
#include "obstacle_decision.h"	/* FR9 side decision (pure policy) */

#define S5_SCAN_MAX_POINTS	48

/* "In the car's path": |x| <= half the car + clearance.  The obstacle is
   the nearest return INSIDE the path (FR7: "on or near the line"); things
   outside it are side walls, used for the clearance. */
#define S5_PATH_HALF_CM		(S5_CAR_WIDTH_CM / 2 + S5_BYPASS_CLEAR_CM)

typedef struct {
	B	deg;		/* servo angle, left negative */
	UH	dist_cm;	/* 9-bit code: 0 bad, 511 nothing */
} S5_SCAN_POINT;

#define S5_CLIP_LEFT		1	/* object runs past the left sweep end */
#define S5_CLIP_RIGHT		2

/* Bypass side */
#define S5_SIDE_NONE		0	/* blocked or invalid: stay stopped */
#define S5_SIDE_LEFT		1
#define S5_SIDE_RIGHT		2

typedef struct {
	UB		n;			/* points used, sorted by angle */
	UB		valid;			/* 0 = do NOT use (FR12) */
	S5_SCAN_POINT	pt[S5_SCAN_MAX_POINTS];

	/* FR8 results, filled by scan_analyse() (cm, x = sideways, left -) */
	B		left_edge_deg;		/* raw edges as seen by the beam */
	B		right_edge_deg;
	B		closest_deg;
	UH		closest_cm;		/* nearest point (location) */
	H		obj_left_x;		/* corrected object edges incl. margin */
	H		obj_right_x;
	UH		width_cm;		/* beam-corrected + margin */
	UH		clear_left_cm;		/* free sideways space beside it */
	UH		clear_right_cm;
	UB		side;			/* S5_SIDE_xxx, from scan_decide */
	UB		why;			/* OBS_WHY_xxx: reason for side */
	UB		clipped;		/* S5_CLIP_xxx: edge beyond the sweep */
	UH		shift_cm;		/* sideways move to pass (0 if NONE) */
	UW		t_ms;			/* when the scan finished */
	UW		duration_ms;		/* how long it took (A15) */
} S5_SCAN;

IMPORT ER	scan_run(S5_SCAN *s);		/* sweep + measure (blocking) */
IMPORT ER	scan_analyse(S5_SCAN *s);	/* FR8 geometry, pure maths */
IMPORT UB	scan_choose_side(const S5_SCAN *s); /* FR9 side or NONE */
/* Fill side/why/shift_cm from the scan_analyse() result.  Decision only:
   it never commands motion.  Returns the side (S5_SIDE_NONE = stay). */
IMPORT UB	scan_decide(S5_SCAN *s, ER analyse_er);
IMPORT void	scan_print(const S5_SCAN *s);	/* log for A14/A15 evidence */

/* IF-S5-03: copy of the last completed scan (for Motor Control /
   telemetry later).  E_OBJ if no scan has been done yet. */
IMPORT ER	s5_get_scan(S5_SCAN *out);
IMPORT void	s5_publish_scan(const S5_SCAN *s);	/* us_task only */

/* exported for the unit test */
IMPORT INT	s5_sin1000(INT deg);
IMPORT INT	s5_cos1000(INT deg);

#endif /* SCAN_H */
