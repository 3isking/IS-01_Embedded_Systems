/*
 *	subsystem5_test.c
 *	On-target tests for subsystem 5.  Built only with: make TEST=1
 *	Record results in testing/subsystem5/TEST_LOG.md.  IDs: S5-U01, ...
 *
 *	The tests only READ us_task's results; they never touch the sensor
 *	pins themselves (one owning task per peripheral).
 *	S5-U02/U03 need an object 5-200 cm in front of the sensor.
 */

#include "subsystem5.h"
#include "drv_ultrasonic.h"
#include "drv_servo.h"
#include "scan.h"
#include "../test_report.h"

#if APP_TEST

/* Synthetic scans for the geometry tests (S5-U16..U18).  Points come from
   a simulation with the CALIBRATED beam (17 deg half-angle, 26/10) of a
   10 cm box at 30 cm: alone, with a wall 15 cm to its left, and a wall
   straight across.  U20 is Bryan's real scan of a 9 cm box (26/10). */
static const B  box_deg[]  = { -60,-50,-40,-30,-29,-26,-23,-20,-10,0,10,20,21,24,27,30,40,50,60 };
static const UH box_cm[]   = { 511,511,511,511,511, 30, 30, 30, 30,30,30,30,30,30,511,511,511,511,511 };
static const B  wall_deg[] = { -60,-50,-40,-30,-20,-10,0,10,20,21,24,27,30,40,50,60 };
static const UH wall_cm[]  = {  21, 22, 24, 27, 30, 30,30,30,30,30,30,511,511,511,511,511 };
static const B  blk_deg[]  = { -60,-50,-40,-30,-20,-10,0,10,20,30,40,50,60 };
static const UH blk_cm[]   = {  41, 36, 33, 31, 30, 30,30,30,30,31,33,36,41 };
static const B  real_deg[] = { -60,-50,-40,-30,-29,-26,-23,-20,-10,0,10,20,30,31,34,37,40,50,60 };
static const UH real_cm[]  = { 110,109,109,109,110,110,109, 32, 31,30,30,31,32,138,113,94,94,94,93 };

LOCAL void fake_scan(S5_SCAN *s, const B *deg, const UH *cm, UW n)
{
	UW i;

	s->n = (UB)n;
	s->valid = 1;
	s->side = S5_SIDE_NONE;
	for (i = 0; i < n; i++) {
		s->pt[i].deg = deg[i];
		s->pt[i].dist_cm = cm[i];
	}
}

LOCAL INT one_bit_set(UINT p)
{
	p &= S5_FLG_ALL;
	return p != 0 && (p & (p - 1)) == 0;
}

EXPORT void subsystem5_test(void)
{
	UW		t0, ok0, err0;
	S5_RANGE	r;
	T_RFLG		rflg;
	SYSTIM		now;
	ER		er;

	TEST_INIT();

	/* us_task may still be doing its start-up scan: wait for it */
	for (t0 = 0; !s5_ready && t0 < 150; t0++) {
		tk_dly_tsk(100);
	}

	/* S5-U01: the 1 us hardware timer advances (~1000 us per 1 ms) */
	t0 = us_time_us();
	tk_dly_tsk(10);
	TEST_CHECK("S5-U01", (UW)(us_time_us() - t0) >= 9000,
		   "1 us timer counts");

	/* S5-U02: sensor answers: >= 80 % of the pings in 1 s */
	ok0 = s5_ok_count;
	err0 = s5_err_count;
	tk_dly_tsk(1000);
	TEST_CHECK("S5-U02", (s5_ok_count - ok0) * 10 >= 8 * (1000 / S5_US_PERIOD_MS),
		   "HC-SR04 returns >= 80 % valid echoes in 1 s (object in range)");

	/* S5-U03: reading is plausible (2 cm .. max range) */
	TEST_CHECK("S5-U03", s5_last_mm >= 20 && s5_last_mm <= S5_US_MAX_RANGE_MM,
		   "latest distance within 20 mm .. max range");

	/* S5-U04: 9-bit distance code (Tribunal 1: 0 = bad, 511 = none) */
	TEST_CHECK("S5-U04",
		   s5_dist_code(US_ERR_NO_RISE, 0)  == S5_DIST_BAD  &&
		   s5_dist_code(US_ERR_BUSY, 0)     == S5_DIST_BAD  &&
		   s5_dist_code(US_ERR_GLITCH, 0)   == S5_DIST_BAD  &&
		   s5_dist_code(US_ERR_NO_FALL, 0)  == S5_DIST_NONE &&
		   s5_dist_code(US_OK, 0)           == 1            &&
		   s5_dist_code(US_OK, 234)         == 23           &&
		   s5_dist_code(US_OK, 235)         == 24           &&
		   s5_dist_code(US_OK, 9999999)     == S5_DIST_MAX_CM,
		   "distance code: bad=0, none=511, cm rounded, clamped 1..510");

	/* S5-U05 (IF-S5-02): getter works and the data is fresh */
	er = s5_get_range(&r);
	tk_get_tim(&now);
	TEST_CHECK("S5-U05", er == E_OK && (UW)(now.lo - r.t_ms) <= 3 * S5_US_PERIOD_MS,
		   "s5_get_range returns data younger than 3 ping periods");
	TEST_CHECK("S5-U06", s5_get_range(NULL) == E_PAR,
		   "s5_get_range rejects a NULL pointer");

	/* S5-U07 (IF-S5-01): exactly one flag bit, matching the getter state */
	tk_ref_flg(flg_obstacle, &rflg);
	s5_get_range(&r);
	TEST_CHECK("S5-U07", one_bit_set(rflg.flgptn) &&
		   ((r.state == S5_ST_CLEAR   && (rflg.flgptn & S5_FLG_CLEAR))   ||
		    (r.state == S5_ST_BLOCKED && (rflg.flgptn & S5_FLG_BLOCKED)) ||
		    (r.state == S5_ST_PIVOT   && (rflg.flgptn & S5_FLG_BLOCKED)) ||
		    (r.state == S5_ST_FAULT   && (rflg.flgptn & S5_FLG_FAULT))),
		   "flg_obstacle has one bit set and it matches S5_RANGE.state");

	/* S5-U08: decision matches the distance (no BAD code -> not FAULT) */
	TEST_CHECK("S5-U08",
		   (r.dist_cm != S5_DIST_BAD && r.dist_cm <= S5_STOP_CM) ?
			   r.state == S5_ST_BLOCKED : 1,
		   "valid reading <= S5_STOP_CM -> state BLOCKED");

	/* S5-U09: median filter (odd n = middle, even n = closer value) */
	{
		static const UH a[3] = { 50, 12, 48 };	/* one spike */
		static const UH b[3] = { 20, 511, 22 };	/* one "nothing" */
		static const UH c[2] = { 40, 25 };
		TEST_CHECK("S5-U09",
			   s5_median(a, 3) == 48 && s5_median(b, 3) == 22 &&
			   s5_median(c, 2) == 25 && s5_median(a, 1) == 50 &&
			   s5_median(a, 0) == S5_DIST_BAD,
			   "median of 3 removes a single spike; 2 values -> closer");
	}

	/* S5-U10: fault reason codes (A13) */
	TEST_CHECK("S5-U10",
		   s5_err_code(US_OK)          == S5_ERR_NONE      &&
		   s5_err_code(US_ERR_NO_RISE) == S5_ERR_NO_ECHO    &&
		   s5_err_code(US_ERR_BUSY)    == S5_ERR_STUCK_HIGH &&
		   s5_err_code(US_ERR_NO_FALL) == S5_ERR_OUT_OF_RANGE &&
		   s5_err_code(US_ERR_GLITCH)  == S5_ERR_GLITCH,
		   "driver errors map to S5_ERR reasons");

	/* S5-U11: timing bounds (A15) */
	TEST_CHECK("S5-U11",
		   s5_timing.pings > 10 &&
		   s5_timing.meas_us_max <= 25000 &&
		   s5_timing.period_ms_max <= S5_US_PERIOD_MS + 20 &&	/* 10 ms tick */
		   s5_timing.decide_us_max <= 5000,
		   "ping <= 25 ms, period <= ping period + 30 ms, decide <= 5 ms");

	/* S5-U12: Tribunal 1 "Obstacle Stop Priority": detection -> stop
	   command within 200 ms (worst case, from measured timing) */
	TEST_CHECK("S5-U12", s5_stop_latency_ms() <= S5_STOP_BUDGET_MS,
		   "worst-case detection-to-stop latency <= 200 ms");

#if S5_ECHO_IRQ
	/* S5-U13: Echo interrupt is live (2 edges per good ping) */
	TEST_CHECK("S5-U13", s5_ok_count > 0 && s5_echo_irqs >= 2 * s5_ok_count,
		   "Echo edge interrupts received (>= 2 per valid ping)");
#endif

	/* S5-U14: stop-distance calculator is consistent (A15) */
	TEST_CHECK("S5-U14",
		   s5_stop_cm_needed() >= S5_CALC_BRAKE_CM + S5_CALC_MARGIN_CM,
		   "stop-distance calculator includes braking + margin");
	tm_printf((UB*)"[TEST] subsystem5 timing: ping max %d us, period max %d ms, valid gap max %d ms, decide max %d us\n",
		  s5_timing.meas_us_max, s5_timing.period_ms_max,
		  s5_timing.valid_gap_ms_max, s5_timing.decide_us_max);

	/* S5-U15: servo angle -> pulse width, clamped to the scan limits */
	TEST_CHECK("S5-U15",
		   servo_deg_to_us(0) == S5_SERVO_US_CENTER &&
		   servo_deg_to_us(90) == servo_deg_to_us(S5_SERVO_DEG_MAX) &&
		   servo_deg_to_us(-90) == servo_deg_to_us(S5_SERVO_DEG_MIN) &&
		   servo_deg_to_us(S5_SERVO_DEG_MAX) <= S5_SERVO_US_MAX &&
		   servo_deg_to_us(S5_SERVO_DEG_MIN) >= S5_SERVO_US_MIN,
		   "servo: 0 deg = centre, angles clamped, pulses within safe limits");

	/* S5-U16..U18: FR8 geometry and FR9 side choice on synthetic scans */
	{
		static S5_SCAN sc;	/* static: keep it off the test stack */
		UH need = S5_CAR_WIDTH_CM + 2 * S5_BYPASS_CLEAR_CM;

		fake_scan(&sc, box_deg, box_cm, sizeof box_deg);
		er = scan_analyse(&sc);
		sc.side = scan_choose_side(&sc);
		TEST_CHECK("S5-U16", er == E_OK && sc.closest_cm == 30 &&
			   sc.width_cm >= 10 - 2 && sc.width_cm <= 10 + 5 &&
			   sc.side != S5_SIDE_NONE,
			   "10 cm box at 30 cm: width within +5/-2 cm (FR8), a side is free");
		tm_printf((UB*)"[TEST] subsystem5 scan box: width %d cm, clear L %d R %d, side %d\n",
			  sc.width_cm, sc.clear_left_cm, sc.clear_right_cm, sc.side);

		fake_scan(&sc, wall_deg, wall_cm, sizeof wall_deg);
		er = scan_analyse(&sc);
		sc.side = scan_choose_side(&sc);
		/* with a 17 deg beam the near wall can merge into the box (width
		   errs wider -- safe); the decision must still be RIGHT */
		TEST_CHECK("S5-U17", er == E_OK &&
			   sc.clear_left_cm < need && sc.side == S5_SIDE_RIGHT,
			   "box + wall 15 cm left: left too narrow -> RIGHT (FR9)");

		fake_scan(&sc, blk_deg, blk_cm, sizeof blk_deg);
		er = scan_analyse(&sc);
		(void)scan_decide(&sc, er);
		TEST_CHECK("S5-U18", er == E_IO && sc.why == OBS_WHY_GUESS &&
			   sc.side == OBS_DEFAULT_SIDE,
			   "wall wider than sweep: guarded best guess (equal ends -> default side)");

		/* S5-U20: Bryan's real scan of a 9 cm box at 30 cm (A14 evidence) */
		fake_scan(&sc, real_deg, real_cm, sizeof real_deg);
		er = scan_analyse(&sc);
		sc.side = scan_choose_side(&sc);
		TEST_CHECK("S5-U20", er == E_OK && sc.width_cm >= 9 - 2 &&
			   sc.width_cm <= 9 + 5 && sc.side != S5_SIDE_NONE,
			   "real scan, 9 cm box @30 cm: width within +5/-2 cm (FR8)");
		tm_printf((UB*)"[TEST] subsystem5 scan real 9 cm box: width %d cm\n", sc.width_cm);

		sc.valid = 0;
		TEST_CHECK("S5-U19", scan_choose_side(&sc) == S5_SIDE_NONE &&
			   scan_analyse(&sc) != E_OK,
			   "invalid scan never gives a bypass side (FR12)");
	}

	tm_printf((UB*)"[TEST] subsystem5 info: last=%d mm code=%d state=%d flg=0x%x ok=%d err=%d in 1 s\n",
		  s5_last_mm, r.dist_cm, r.state, rflg.flgptn,
		  s5_ok_count - ok0, s5_err_count - err0);

	TEST_SUMMARY("subsystem5");
}

#endif /* APP_TEST */
