/*
 *	subsystem2_test.c
 *	On-target tests for subsystem 2.  Built only with: make TEST=1
 *	Record results in testing/subsystem2/TEST_LOG.md.
 */

#include "subsystem2.h"
#include "../test_report.h"

#if APP_TEST

EXPORT void subsystem2_test(void)
{
	T_RSEM	rsem;
	T_RMPF	rmpf;
	UW	seq;
	INT	v, bad = 0;

	TEST_INIT();

	/* S2-U01: every sample value is inside the documented 0..100 range */
	for (seq = 0; seq < 40; seq++) {
		v = s2_make_value(seq);
		if (v < 0 || v > 100) bad++;
	}
	TEST_CHECK("S2-U01", bad == 0, "sample values stay within 0..100");

	/* S2-U02: flow control never over- or under-counts */
	TEST_CHECK("S2-U02",
		   tk_ref_sem(sem_slots, &rsem) == E_OK &&
		   rsem.semcnt >= 0 && rsem.semcnt <= S2_POOL_COUNT &&
		   tk_ref_mpf(mpf_samples, &rmpf) == E_OK &&
		   rmpf.frbcnt <= S2_POOL_COUNT,
		   "free slots and free blocks within pool size");

    /* No movement: exercise deadlines with both commanded duties at zero.
       The motor demo is disabled automatically in APP_TEST builds. */
    motor_stop();
    motor_feedback_t feedback = motor_get_feedback();
    TEST_CHECK("S2-M01", feedback.status == MOTOR_STOPPED &&
               feedback.commanded_left_duty_percent == 0.0f &&
               feedback.commanded_right_duty_percent == 0.0f &&
               !feedback.measured_motion_available,
               "motor starts stopped with no measured motion");
    TEST_CHECK("S2-M02", motor_run_for(0.0f, 0.0f, 50),
               "zero-output timed command accepted");
    tk_dly_tsk(100);
    /* Feedback also services expiry; this checks deadline semantics,
       not the motor task scheduling latency. */
    feedback = motor_get_feedback();
    TEST_CHECK("S2-M03", feedback.status == MOTOR_FINISHED &&
               !feedback.timed_command && feedback.remaining_ms == 0,
               "elapsed command reports finished");
    motor_stop();

	TEST_SUMMARY("subsystem2");
}

#endif /* APP_TEST */
