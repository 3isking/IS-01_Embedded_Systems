/*
 *	scan.c
 *	Subsystem 5 -- servo scan, FR8 geometry and FR9 side choice.
 *
 *	Where it fits (Week 6 Figure 6, obstacle statechart):
 *	  ForwardMonitoring   -> us_task: ping ahead, CLEAR/BLOCKED
 *	  Detection (hold)    -> BLOCKED: Motor Control stops.  On the team car
 *	                         us_task must wait for Buddy 2's "stopped"
 *	                         acknowledgement before scanning (TBD).
 *	  Scanning            -> scan_run()
 *	  PlanningBypass      -> scan_analyse() + scan_decide() (obstacle_decision.h)
 *	  Bypassing           -> motion segments to Motor Control (Buddy 2, TBD)
 *	  ReacquiringLine     -> 50 cm odometry + line-found (Buddy 2/3, TBD)
 *	A blocked route or invalid scan returns S5_SIDE_NONE: stay stopped.
 *
 *	Geometry (0 deg = straight ahead, left negative):
 *	    x = d * sin(a)   sideways      y = d * cos(a)   ahead
 *	Integer only: sin/cos come from a table scaled by 1000 (no floats,
 *	Tribunal 1 CR1 bit budget).
 */

#include "scan.h"
#include "drv_servo.h"
#include "drv_ultrasonic.h"

#define US_MIN_GAP_MS	60		/* HC-SR04: >= 60 ms between pings */

/* sin(a) * 1000 for a = 0..90 deg */
LOCAL const H sin_tab[91] = {
	0, 17, 35, 52, 70, 87, 105, 122, 139, 156, 174, 191, 208,
	225, 242, 259, 276, 292, 309, 326, 342, 358, 375, 391, 407, 423,
	438, 454, 469, 485, 500, 515, 530, 545, 559, 574, 588, 602, 616,
	629, 643, 656, 669, 682, 695, 707, 719, 731, 743, 755, 766, 777,
	788, 799, 809, 819, 829, 839, 848, 857, 866, 875, 883, 891, 899,
	906, 914, 921, 927, 934, 940, 946, 951, 956, 961, 966, 970, 974,
	978, 982, 985, 988, 990, 993, 995, 996, 998, 999, 999, 1000, 1000
};

LOCAL S5_SCAN	last_scan;		/* protected by mtx_s5_range */
LOCAL BOOL	have_scan;
LOCAL INT	servo_at = 0;		/* where the servo was last sent */

EXPORT INT s5_sin1000(INT deg)
{
	if (deg < -90) deg = -90;
	if (deg > 90)  deg = 90;
	return (deg < 0) ? -sin_tab[-deg] : sin_tab[deg];
}

EXPORT INT s5_cos1000(INT deg)
{
	if (deg < 0) deg = -deg;
	if (deg > 90) deg = 90;
	return sin_tab[90 - deg];
}

LOCAL BOOL is_range(UH d)		/* a real distance (not bad, not nothing) */
{
	return d != S5_DIST_BAD && d != S5_DIST_NONE;
}

/* Move, wait for the servo, ping S5_SCAN_PINGS times, keep the median of
   the good pings (BAD only if every ping was bad). */
LOCAL UH measure_at(INT deg)
{
	UH		codes[S5_SCAN_PINGS];
	UW		n = 0, k;
	US_READING	r;
	ER		er;
	INT		move = (deg > servo_at) ? deg - servo_at : servo_at - deg;
	UW		settle = (UW)move * S5_SERVO_SETTLE_MS / S5_SCAN_STEP_DEG;

	if (settle < US_MIN_GAP_MS) {
		settle = US_MIN_GAP_MS;		/* also keeps the ping gap */
	}
	if (settle > S5_SERVO_FIRST_MS) {
		settle = S5_SERVO_FIRST_MS;
	}
	servo_set_deg(deg);
	servo_at = deg;
	tk_dly_tsk(settle);

	for (k = 0; k < S5_SCAN_PINGS; k++) {
		if (k > 0) {
			tk_dly_tsk(US_MIN_GAP_MS);
		}
		r.dist_mm = 0;
		er = us_measure(&r);
		codes[n] = s5_dist_code(er, r.dist_mm);
		if (codes[n] != S5_DIST_BAD) {
			n++;			/* keep good ones only */
		}
	}
	return (n == 0) ? S5_DIST_BAD : s5_median(codes, n);
}

LOCAL void add_point(S5_SCAN *s, INT deg)
{
	if (s->n < S5_SCAN_MAX_POINTS) {
		s->pt[s->n].deg = (B)deg;
		s->pt[s->n].dist_cm = measure_at(deg);
		s->n++;
	}
}

LOCAL void sort_points(S5_SCAN *s)
{
	UW		i, j;
	S5_SCAN_POINT	x;

	for (i = 1; i < s->n; i++) {		/* insertion sort, n <= 48 */
		x = s->pt[i];
		for (j = i; j > 0 && s->pt[j - 1].deg > x.deg; j--) {
			s->pt[j] = s->pt[j - 1];
		}
		s->pt[j] = x;
	}
}

/* Index of the nearest real return INSIDE the car's path among the first
   n points, or -1 if the path is empty. */
LOCAL INT nearest_in_path(const S5_SCAN *s, UW n)
{
	UW	i;
	INT	best = -1, x;
	UH	d;

	for (i = 0; i < n; i++) {
		d = s->pt[i].dist_cm;
		if (!is_range(d)) {
			continue;
		}
		x = (INT)d * s5_sin1000(s->pt[i].deg) / 1000;
		if (x < 0) {
			x = -x;
		}
		if (x <= S5_PATH_HALF_CM &&
		    (best < 0 || d < s->pt[best].dist_cm)) {
			best = (INT)i;
		}
	}
	return best;
}

EXPORT ER scan_run(S5_SCAN *s)
{
	INT	deg;
	UW	i, coarse_n, good = 0;
	UH	close, lim;
	BOOL	oa, ob;
	SYSTIM	t0, t1;

	if (s == NULL) {
		return E_PAR;
	}
	*s = (S5_SCAN){0}; /* discard geometry from the previous obstacle */
	s->side = S5_SIDE_NONE;
	tk_get_tim(&t0);

	/* 1. coarse sweep, left to right */
	for (deg = S5_SERVO_DEG_MIN; deg <= S5_SERVO_DEG_MAX; deg += S5_SCAN_STEP_DEG) {
		add_point(s, deg);
	}
	coarse_n = s->n;

	/* 2. fine sweep between coarse neighbours where object/background
	      changes, to place the edges more exactly (going back right to
	      left so the servo moves less) */
	i = (UW)nearest_in_path(s, coarse_n);
	close = ((INT)i >= 0) ? s->pt[i].dist_cm : 0;
	if (close != 0 && close <= S5_SCAN_OBJ_MAX_CM) {
		lim = close + S5_SCAN_DEPTH_CM;
		for (i = coarse_n - 1; i > 0; i--) {
			oa = is_range(s->pt[i - 1].dist_cm) && s->pt[i - 1].dist_cm <= lim;
			ob = is_range(s->pt[i].dist_cm) && s->pt[i].dist_cm <= lim;
			if (oa != ob) {
				for (deg = s->pt[i].deg - S5_SCAN_FINE_DEG;
				     deg > s->pt[i - 1].deg; deg -= S5_SCAN_FINE_DEG) {
					add_point(s, deg);
				}
			}
		}
	}
	sort_points(s);

	/* 3. valid only if at least S5_SCAN_MIN_GOOD_PCT of the points are
	      good (FR12: invalid sensing must not authorise motion).  BAD
	      points that remain are treated as obstacle/wall by the analysis. */
	for (i = 0; i < s->n; i++) {
		if (s->pt[i].dist_cm != S5_DIST_BAD) {
			good++;
		}
	}
	s->valid = (good * 100 >= (UW)s->n * S5_SCAN_MIN_GOOD_PCT) ? 1 : 0;

	/* 4. face forward again for ForwardMonitoring */
	(void)measure_at(0);

	tk_get_tim(&t1);
	s->t_ms = t1.lo;
	s->duration_ms = (UW)(t1.lo - t0.lo);
	return s->valid ? E_OK : E_IO;
}

/* Walk from index c in direction dir (-1 / +1); return the last index
   that still belongs to the object. */
LOCAL INT grow(const S5_SCAN *s, INT c, INT dir, UH lim)
{
	INT	i = c, j, lx, ly, x, y, dx, dy;
	UH	d = s->pt[c].dist_cm;

	lx = (INT)d * s5_sin1000(s->pt[c].deg) / 1000;
	ly = (INT)d * s5_cos1000(s->pt[c].deg) / 1000;
	for (j = c + dir; j >= 0 && j < (INT)s->n; j += dir) {
		d = s->pt[j].dist_cm;
		if (d == S5_DIST_BAD) {
			i = j;				/* unknown: keep it */
			continue;
		}
		if (!is_range(d) || d > lim) {
			break;				/* background */
		}
		x = (INT)d * s5_sin1000(s->pt[j].deg) / 1000;
		y = (INT)d * s5_cos1000(s->pt[j].deg) / 1000;
		dx = x - lx;
		dy = y - ly;
		if (dx * dx + dy * dy > S5_SCAN_GAP_CM * S5_SCAN_GAP_CM) {
			break;				/* a different object */
		}
		i = j;
		lx = x;
		ly = y;
	}
	return i;
}

EXPORT ER scan_analyse(S5_SCAN *s)
{
	INT	i, c = -1, L, R, aL, aR, dL, dR, xL, xR, x, y, ymax, wl, wr;
	UH	d, lim;
	INT	n;

	if (s == NULL || !s->valid || s->n == 0) {
		return E_PAR;
	}
	n = s->n;

	/* closest point in the car's path = location of the obstacle (FR8) */
	c = nearest_in_path(s, (UW)n);
	if (c < 0 || s->pt[c].dist_cm > S5_SCAN_OBJ_MAX_CM) {
		return E_NOEXS;			/* nothing close enough */
	}
	s->closest_cm  = s->pt[c].dist_cm;
	s->closest_deg = s->pt[c].deg;
	lim = s->closest_cm + S5_SCAN_DEPTH_CM;

	/* grow the object left and right from the closest point while the
	   next return is close in SPACE to the last one (so a side wall is not
	   merged into the obstacle).  A BAD point counts as object (unknown =
	   assume blocked) and is compared against the last real point. */
	L = grow(s, c, -1, lim);
	R = grow(s, c, +1, lim);
	s->left_edge_deg  = s->pt[L].deg;
	s->right_edge_deg = s->pt[R].deg;
	/* An edge at the sweep end is not a real edge: the object continues
	 * past it.  ONE such edge: that side is blocked (below) and the width
	 * is a lower bound.  BOTH: geometry is still filled in (edges at the
	 * sweep ends) so the decision can make a guarded best guess, but the
	 * result is E_IO (width unknown). */
	s->clipped = (UB)((L == 0 ? S5_CLIP_LEFT : 0) | (R == n - 1 ? S5_CLIP_RIGHT : 0));

	/* beam correction: pull each REAL edge in by the beam half-angle.
	   A clipped edge stays at the sweep end (never pulled inwards). */
	aL = s->pt[L].deg + ((s->clipped & S5_CLIP_LEFT)  ? 0 : S5_BEAM_HALF_DEG);
	aR = s->pt[R].deg - ((s->clipped & S5_CLIP_RIGHT) ? 0 : S5_BEAM_HALF_DEG);
	if (aL > aR) {
		aL = aR = s->closest_deg;	/* narrower than the beam */
	}
	dL = is_range(s->pt[L].dist_cm) ? s->pt[L].dist_cm : s->closest_cm;
	dR = is_range(s->pt[R].dist_cm) ? s->pt[R].dist_cm : s->closest_cm;
	xL = dL * s5_sin1000(aL) / 1000;
	xR = dR * s5_sin1000(aR) / 1000;

	/* margin split over both sides: the object is treated as wider */
	s->obj_left_x  = (H)(xL - S5_WIDTH_MARGIN_CM / 2);
	s->obj_right_x = (H)(xR + (S5_WIDTH_MARGIN_CM + 1) / 2);
	s->width_cm    = (UH)(s->obj_right_x - s->obj_left_x);

	/* side walls: nearest return beside the object, up to CORRIDOR past
	   it.  No return on a side = open (clamped to S5_DIST_MAX_CM below).
	   Space past the sweep edge is not proven empty here: the bypass only
	   drives into it with the forward ultrasonic active, which stops it on
	   anything there.  A BAD reading still counts as a wall. */
	ymax = s->closest_cm + S5_SCAN_CORRIDOR_CM;
	wl = -2 * S5_DIST_MAX_CM;
	wr =  2 * S5_DIST_MAX_CM;
	for (i = 0; i < n; i++) {
		if (i >= L && i <= R) {
			continue;			/* the obstacle itself */
		}
		d = s->pt[i].dist_cm;
		if (d == S5_DIST_NONE) {
			continue;			/* nothing that way */
		}
		if (d == S5_DIST_BAD) {
			d = s->closest_cm;		/* unknown: assume a wall here */
		}
		x = (INT)d * s5_sin1000(s->pt[i].deg) / 1000;
		y = (INT)d * s5_cos1000(s->pt[i].deg) / 1000;
		if (y > ymax) {
			continue;			/* far background */
		}
		if (i < L && x > wl) {
			wl = x;				/* nearest wall on the left */
		}
		if (i > R && x < wr) {
			wr = x;				/* nearest wall on the right */
		}
	}
	x = s->obj_left_x - wl;
	s->clear_left_cm  = (UH)((x < 0) ? 0 : (x > S5_DIST_MAX_CM) ? S5_DIST_MAX_CM : x);
	x = wr - s->obj_right_x;
	s->clear_right_cm = (UH)((x < 0) ? 0 : (x > S5_DIST_MAX_CM) ? S5_DIST_MAX_CM : x);

	/* If the object runs off the edge of the scan, what is beyond is
	   unknown: that side is blocked (never assume free space). */
	if (L == 0) {
		s->clear_left_cm = 0;
	}
	if (R == n - 1) {
		s->clear_right_cm = 0;
	}
	return (L == 0 && R == n - 1) ? E_IO : E_OK;
}

LOCAL ObstacleInput decision_input(const S5_SCAN *s, ER analyse_er)
{
	ObstacleInput in = {0};

	in.scan = (s == NULL || !s->valid)	? OBS_SCAN_INVALID :
		  (analyse_er == E_OK)		? OBS_SCAN_OK :
		  (analyse_er == E_NOEXS)	? OBS_SCAN_NO_OBJECT :
		  (analyse_er == E_IO)		? OBS_SCAN_CLIPPED :
						  OBS_SCAN_INVALID;
	if (s != NULL) {
		in.obj_left_x     = s->obj_left_x;
		in.obj_right_x    = s->obj_right_x;
		in.clear_left_cm  = s->clear_left_cm;
		in.clear_right_cm = s->clear_right_cm;
		if (s->n > 0) {			/* readings at the sweep ends */
			in.end_left_cm  = s->pt[0].dist_cm;
			in.end_right_cm = s->pt[s->n - 1].dist_cm;
		}
	}
	in.car_width_cm = S5_CAR_WIDTH_CM;
	in.clearance_cm = S5_BYPASS_CLEAR_CM;		/* FR9 */
	return in;
}

/* FR9 decision only: which side, and why.  Never commands motion. */
EXPORT UB scan_decide(S5_SCAN *s, ER analyse_er)
{
	ObstacleInput		in = decision_input(s, analyse_er);
	ObstacleDecision	d = obstacle_decide(&in);

	if (s != NULL) {
		s->side     = d.side;
		s->why      = d.why;
		s->shift_cm = d.shift_cm;
	}
	return d.side;
}

/* Side for a scan that scan_analyse() already accepted (kept for tests) */
EXPORT UB scan_choose_side(const S5_SCAN *s)
{
	ObstacleInput in = decision_input(s, E_OK);

	return obstacle_decide(&in).side;
}

EXPORT void scan_print(const S5_SCAN *s)
{
	UW i;
	static const char *side_str[] = { "NONE (stay stopped)", "LEFT", "RIGHT" };

	tm_printf((UB*)"scan: decision %s (%s), shift %d cm\n",
		  side_str[(s->side <= 2) ? s->side : 0], obstacle_why_str(s->why),
		  s->shift_cm);
	tm_printf((UB*)"scan: %d points in %d ms, %s\n", s->n, s->duration_ms,
		  s->valid ? "valid" : "INVALID");
	for (i = 0; i < s->n; i++) {
		tm_printf((UB*)"scan:   %4d deg  %3d cm\n", s->pt[i].deg, s->pt[i].dist_cm);
	}
	if (!s->valid) {
		tm_printf((UB*)"scan: width unavailable -- insufficient echoes, no object, or obstacle extends beyond sweep\n");
	}
	if (s->valid) {
		tm_printf((UB*)"scan: closest %d cm at %d deg | edges %d..%d deg | width %d cm"
			  " | clear L %d cm R %d cm | bypass %s\n",
			  s->closest_cm, s->closest_deg, s->left_edge_deg, s->right_edge_deg,
			  s->width_cm, s->clear_left_cm, s->clear_right_cm,
			  side_str[(s->side <= 2) ? s->side : 0]);
		/* How far sideways the sweep can see at the obstacle's depth.
		   Too close and no side can ever show enough room. */
		{
			INT reach = (INT)s->closest_cm * s5_sin1000(S5_SERVO_DEG_MAX)
				    / s5_cos1000(S5_SERVO_DEG_MAX);
			INT need = S5_CAR_WIDTH_CM + 2 * S5_BYPASS_CLEAR_CM + s->width_cm / 2;
			if (reach < need) {
				tm_printf((UB*)"scan: note: at %d cm the sweep only sees %d cm sideways"
					  " (needs ~%d) -- obstacle too close to judge the sides;"
					  " test at the stop distance (%d cm)\n",
					  s->closest_cm, reach, need, S5_STOP_CM);
			}
		}
	}
}

/* Store a finished scan for s5_get_scan() (called by us_task) */
EXPORT void s5_publish_scan(const S5_SCAN *s)
{
	tk_loc_mtx(mtx_s5_range, TMO_FEVR);
	last_scan = *s;
	have_scan = TRUE;
	tk_unl_mtx(mtx_s5_range);
}

EXPORT ER s5_get_scan(S5_SCAN *out)
{
	ER er;

	if (out == NULL) {
		return E_PAR;
	}
	er = tk_loc_mtx(mtx_s5_range, 5);
	if (er < E_OK) {
		return er;
	}
	if (have_scan) {
		*out = last_scan;
	}
	tk_unl_mtx(mtx_s5_range);
	return have_scan ? E_OK : E_OBJ;
}
