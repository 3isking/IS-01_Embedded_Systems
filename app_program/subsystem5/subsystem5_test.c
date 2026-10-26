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
#include "../test_report.h"

#if APP_TEST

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

	/* S5-U01: the 1 us hardware timer advances (~1000 us per 1 ms) */
	t0 = us_time_us();
	tk_dly_tsk(10);
	TEST_CHECK("S5-U01", (UW)(us_time_us() - t0) >= 9000,
		   "1 us timer counts");

	/* S5-U02: sensor answers. 1 s at 100 ms period = ~10 pings */
	ok0 = s5_ok_count;
	err0 = s5_err_count;
	tk_dly_tsk(1000);
	TEST_CHECK("S5-U02", s5_ok_count - ok0 >= 8,
		   "HC-SR04 returns >= 8 valid echoes in 1 s (object in range)");

	/* S5-U03: reading is plausible (2 cm .. max range) */
	TEST_CHECK("S5-U03", s5_last_mm >= 20 && s5_last_mm <= S5_US_MAX_RANGE_MM,
		   "latest distance within 20 mm .. max range");

	/* S5-U04: 9-bit distance code (Tribunal 1: 0 = bad, 511 = none) */
	TEST_CHECK("S5-U04",
		   s5_dist_code(US_ERR_NO_RISE, 0)  == S5_DIST_BAD  &&
		   s5_dist_code(US_ERR_BUSY, 0)     == S5_DIST_BAD  &&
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
		   s5_err_code(US_ERR_NO_FALL) == S5_ERR_OUT_OF_RANGE,
		   "driver errors map to S5_ERR reasons");

	/* S5-U11: timing bounds (A15) */
	TEST_CHECK("S5-U11",
		   s5_timing.pings > 10 &&
		   s5_timing.meas_us_max <= 25000 &&
		   s5_timing.period_ms_max <= 2 * S5_US_PERIOD_MS &&
		   s5_timing.decide_us_max <= 5000,
		   "ping <= 25 ms, period <= 200 ms, decide <= 5 ms");
	tm_printf((UB*)"[TEST] subsystem5 timing: ping max %d us, period max %d ms, valid gap max %d ms, decide max %d us\n",
		  s5_timing.meas_us_max, s5_timing.period_ms_max,
		  s5_timing.valid_gap_ms_max, s5_timing.decide_us_max);

	tm_printf((UB*)"[TEST] subsystem5 info: last=%d mm code=%d state=%d flg=0x%x ok=%d err=%d in 1 s\n",
		  s5_last_mm, r.dist_cm, r.state, rflg.flgptn,
		  s5_ok_count - ok0, s5_err_count - err0);

	TEST_SUMMARY("subsystem5");
}

#endif /* APP_TEST */
