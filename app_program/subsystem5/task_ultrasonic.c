/*
 *	task_ultrasonic.c
 *	Subsystem 5 -- us_task: owns the HC-SR04 (Trig/Echo pins) and
 *	publishes the obstacle decision to the other subsystems.
 *
 *	Every S5_US_PERIOD_MS (>= 60 ms between pings, HC-SR04 datasheet):
 *	  1. measure                        (drv_ultrasonic.c)
 *	  2. encode to the 9-bit cm code    (0 = bad, 511 = nothing in range)
 *	  3. median of the last 3 valid codes (removes single-echo spikes)
 *	  4. decide CLEAR / BLOCKED / FAULT (with hysteresis)
 *	  5. publish: S5_RANGE copy under mtx_s5_range   (IF-S5-02)
 *	              one bit in flg_obstacle            (IF-S5-01)
 *	  6. beep on BLOCKED (1) and on clearing (2)     (beep.c, optional)
 *	  7. timing + stop-budget report for A15, printed every 5 s
 *	  8. servo scan at start-up and on BLOCKED (scan.c, optional)
 *
 *	Safety rules (Week 6 design, Tribunal 1):
 *	  - an invalid reading never produces CLEAR (ordinary missing echoes
 *	    hold the last state until S5_FAULT_MS; malformed pulses FAULT now)
 *	  - BLOCKED as soon as the filtered distance is <= S5_STOP_CM;
 *	    CLEAR needs S5_CLEAR_COUNT filtered readings beyond S5_CLEAR_CM
 *	  - no valid reading for S5_FAULT_MS -> FAULT (treat as STOP)
 */

#include "subsystem5.h"
#include "drv_ultrasonic.h"
#include "../robot_state.h"
#include "../robot_config.h"
#include "../subsystem1/diagnostics.h"
#include "../subsystem1/telemetry.h"

/* Integrated robot: subsystem 5's pins must match the team pin map.
   S5_BENCH = 1 (Maker Pi Pico bench pins) skips the check, with a warning. */
#if S5_BENCH == 0
_Static_assert(S5_US_TRIG_PIN == ROBOT_US_TRIG_PIN && S5_US_ECHO_PIN == ROBOT_US_ECHO_PIN,
               "Ultrasonic pins must match the integrated Robo Pico pin map "
               "(for the Maker Pi Pico bench set S5_BENCH 1 in s5_config.h)");
#else
#warning "S5_BENCH=1: Maker Pi Pico bench pins -- do NOT flash this build to the robot or commit S5_BENCH 1"
#endif

/* Feature switches S5_BEEP / S5_USE_SCAN / ... are in s5_config.h */
#if S5_BEEP
IMPORT ER	s5_beep_start(void);	/* beep.c */
IMPORT void	s5_beep(INT n);
#else
#define s5_beep_start()	(E_OK)
#define s5_beep(n)	((void)0)
#endif

#if S5_USE_SCAN
#include "scan.h"
#include "drv_servo.h"
LOCAL S5_SCAN	scan_buf;		/* static: keeps 230 bytes off the stack */
LOCAL BOOL	servo_ok;
LOCAL UW obstacle_scan_count;
LOCAL UW last_scan_ms;			/* when the last scan finished */

LOCAL void do_scan(const char *why)
{
	ER er;

	if (!servo_ok) {
		return;
	}
	/* Hold motors independently of range freshness during the whole sweep.
	 * Do not move the servo until the motor owner has published zero duty. */
	robot_scan_begin();
#if ROBOT_DRIVE_ENABLE && !ROBOT_ULTRASONIC_DEBUG_ONLY && !APP_TEST
	{
		UW requested = robot_now_ms();
		RobotSnapshot snapshot;
		BOOL stopped = FALSE;
		while (robot_now_ms() - requested < S5_SCAN_STOP_TIMEOUT_MS) {
			if (robot_snapshot(&snapshot) == E_OK &&
			    (INT)(snapshot.motor.timestamp_ms - requested) >= 0 &&
			    snapshot.mode == ROBOT_OBSTACLE_HOLD &&
			    snapshot.motor.left_duty == 0 && snapshot.motor.right_duty == 0) {
				stopped = TRUE;
				break;
			}
			tk_dly_tsk(10);
		}
		if (!stopped) {
			tm_printf((UB*)"scan: skipped -- motor stop acknowledgement timed out\n");
			robot_request_stop(ROBOT_FAULT_SYSTEM);
			robot_scan_end();
			return;
		}
	}
#endif
	tk_dly_tsk(S5_SCAN_STOP_SETTLE_MS);
	/* Physical work must not depend on diagnostic output or a USB host. */
	er = scan_run(&scan_buf);
	servo_off(); /* centred by scan_run; no servo pulses during driving */
	robot_scan_end();
	// tm_printf((UB*)"scan: completed (%s) -- sensor centred, servo pulses off\n", why);
	if (er == E_OK) {
		er = scan_analyse(&scan_buf);
		if (er == E_NOEXS) {
			tm_printf((UB*)"scan: nothing within %d cm in the car's path\n",
				  S5_SCAN_OBJ_MAX_CM);
		}
	}
	/* FR9 decision only: LEFT / RIGHT / NONE plus the reason.  The car
	 * stays in OBSTACLE_HOLD; nothing here authorizes motion. */
	(void)scan_decide(&scan_buf, er);
	if (er != E_OK) {
		scan_buf.valid = 0; /* no usable geometry to report */
	}
	++obstacle_scan_count;
	{
		SYSTIM t;
		tk_get_tim(&t);
		last_scan_ms = t.lo;
	}
	// tm_printf((UB*)"DECISION: obstacle #%u -> %s (%s) | clear L %u R %u cm,"
	// 	  " need %u | shift %u cm\n",
	// 	  obstacle_scan_count,
	// 	  scan_buf.side == S5_SIDE_LEFT ? "LEFT" :
	// 	  scan_buf.side == S5_SIDE_RIGHT ? "RIGHT" : "NONE (stay stopped)",
	// 	  obstacle_why_str(scan_buf.why),
	// 	  (UINT)scan_buf.clear_left_cm, (UINT)scan_buf.clear_right_cm,
	// 	  (UINT)(S5_CAR_WIDTH_CM + 2 * S5_BYPASS_CLEAR_CM),
	// 	  (UINT)scan_buf.shift_cm);
	{
		RobotObstacle ob = {
			.timestamp_ms = robot_now_ms(),
			.count = (uint16_t)obstacle_scan_count,
			.side = scan_buf.side, .why = scan_buf.why,
			.closest_cm = scan_buf.closest_cm,
			.closest_deg = (int8_t)scan_buf.closest_deg,
			.width_cm = scan_buf.valid ? scan_buf.width_cm : 0,
			.measured_width_cm = scan_buf.valid && scan_buf.width_cm > S5_WIDTH_MARGIN_CM
				? scan_buf.width_cm - S5_WIDTH_MARGIN_CM : 0,
			.width_clipped = scan_buf.valid && scan_buf.clipped,
			.clear_left_cm = scan_buf.clear_left_cm,
			.clear_right_cm = scan_buf.clear_right_cm,
			.shift_cm = scan_buf.shift_cm };
		(void)robot_publish_obstacle(&ob);
		/* Status JSON is at its size bound: send the decision as events */
		telem_log(TELEM_SRC_ULTRA, TELEM_EVT_SIDE, (H)scan_buf.side);
		telem_log(TELEM_SRC_ULTRA, TELEM_EVT_WHY, (H)scan_buf.why);
	}
	// if (scan_buf.valid) {
	// 	tm_printf((UB*)"WIDTH: obstacle #%u estimated width=%s%u cm, distance=%u cm, scan=%u ms\n",
	// 		  obstacle_scan_count, scan_buf.clipped ? ">=" : "", (UINT)scan_buf.width_cm,
	// 		  (UINT)scan_buf.closest_cm, scan_buf.duration_ms);
	// } else {
	// 	tm_printf((UB*)"WIDTH: obstacle #%u unavailable -- incomplete edges or invalid readings\n",
	// 		  obstacle_scan_count);
	// }
	// scan_print(&scan_buf);
#if S5_SCAN_POINTS_LOG
	{
		/* Compact raw points "deg:cm" (0 = bad echo, 511 = nothing), up
		 * to 12 per line: shows WHY a side reads as a wall or as open. */
		UB line[128];
		INT len = 0;
		UW i;
		for (i = 0; i < scan_buf.n; i++) {
			if (len == 0) {
				len = tm_sprintf(line, (UB*)"SCAN PTS #%u:", obstacle_scan_count);
			}
			len += tm_sprintf(line + len, (UB*)" %d:%u",
					  (INT)scan_buf.pt[i].deg, (UINT)scan_buf.pt[i].dist_cm);
			if ((i % 12) == 11 || i + 1 == scan_buf.n) {
				tm_printf((UB*)"%s\n", line);
				len = 0;
			}
		}
	}
#endif
	s5_publish_scan(&scan_buf);
	/* Forward range remains BLOCKED until fresh centred pings clear it.
	 * No scan side measurement is ever published as forward clearance. */
}
#endif

/* Set once us_task has finished starting up (tests wait for it) */
EXPORT volatile BOOL	s5_ready;

/* Debug counters and timing (written only by us_task) */
EXPORT volatile UW	s5_last_mm;
EXPORT volatile UW	s5_ok_count;
EXPORT volatile UW	s5_err_count;
EXPORT S5_TIMING	s5_timing;

/* IF-S5-02 data, protected by mtx_s5_range */
LOCAL S5_RANGE	s5_range = { S5_DIST_BAD, S5_ST_INIT, S5_ERR_NONE, 0, 0 };

/* Driver result -> 9-bit distance code.  Exported for the unit test. */
EXPORT UH s5_dist_code(ER er, UW dist_mm)
{
	UW cm;

	if (er == US_ERR_NO_FALL) {
		return S5_DIST_NONE;		/* echo too long: nothing there */
	}
	if (er != US_OK) {
		return S5_DIST_BAD;		/* no echo / overlap / timer */
	}
	cm = (dist_mm + 5) / 10;		/* round to nearest cm */
	if (cm < 1) {
		cm = 1;				/* 0 is reserved for BAD */
	}
	if (cm > S5_DIST_MAX_CM) {
		cm = S5_DIST_MAX_CM;		/* 511 is reserved for NONE */
	}
	return (UH)cm;
}

/* Driver result -> S5_ERR_xxx reason.  Exported for the unit test. */
EXPORT UB s5_err_code(ER er)
{
	switch (er) {
	case US_OK:		return S5_ERR_NONE;
	case US_ERR_NO_RISE:	return S5_ERR_NO_ECHO;
	case US_ERR_BUSY:	return S5_ERR_STUCK_HIGH;
	case US_ERR_NO_FALL:	return S5_ERR_OUT_OF_RANGE;
	case US_ERR_GLITCH:	return S5_ERR_GLITCH;
	default:		return S5_ERR_TIMER;
	}
}

/* Median of n codes (n <= 8).  Even n -> the lower middle value, i.e. the
   CLOSER one, so the filter errs towards stopping.  Exported for the test. */
EXPORT UH s5_median(const UH *v, UW n)
{
	UH	t[8];
	UW	i, j;
	UH	x;

	if (n == 0) {
		return S5_DIST_BAD;
	}
	if (n > 8) {
		n = 8;
	}
	for (i = 0; i < n; i++) {		/* insertion sort, n is tiny */
		x = v[i];
		for (j = i; j > 0 && t[j - 1] > x; j--) {
			t[j] = t[j - 1];
		}
		t[j] = x;
	}
	return (n & 1) ? t[n / 2] : t[n / 2 - 1];
}

/* IF-S5-02: callable from any task */
EXPORT ER s5_get_range(S5_RANGE *out)
{
	ER er;

	if (out == NULL) {
		return E_PAR;
	}
	er = tk_loc_mtx(mtx_s5_range, 5);	/* bounded wait, ms */
	if (er < E_OK) {
		return er;
	}
	*out = s5_range;
	tk_unl_mtx(mtx_s5_range);
	return E_OK;
}

EXPORT UW s5_range_age_ms(const S5_RANGE *r)
{
	SYSTIM now;

	tk_get_tim(&now);
	return (UW)(now.lo - r->t_ms);
}

LOCAL void publish(UH code, UB state, UB err, UW echo_us, UW t_ms)
{
	tk_loc_mtx(mtx_s5_range, TMO_FEVR);	/* held for a 12-byte copy only */
	s5_range.dist_cm = code;
	s5_range.state   = state;
	s5_range.err     = err;
	s5_range.echo_us = echo_us;
	s5_range.t_ms    = t_ms;
	tk_unl_mtx(mtx_s5_range);

	/* Integrated RobotState: valid ranges (including 511 = echo beyond max
	   range) and every BLOCKED/FAULT decision.  A transient bad echo is not
	   published as fresh data, so persistent failure ages out and stops. */
	{
		RobotRange range = { .timestamp_ms = robot_now_ms(), .distance_cm = code,
			.state = state, .error = (code == S5_DIST_BAD) ? err : 0 };
		if (code != S5_DIST_BAD || state == S5_ST_FAULT) {
			(void)robot_publish_range(&range);
		}
	}
}

LOCAL void set_state_flag(UB state)
{
	UINT bit = (state == S5_ST_CLEAR)   ? S5_FLG_CLEAR :
		   (state == S5_ST_BLOCKED || state == S5_ST_PIVOT) ? S5_FLG_BLOCKED : S5_FLG_FAULT;

	/* Set the new bit first, then clear the others: a task polling
	   S5_FLG_STOP never sees "no bit" during a CLEAR->BLOCKED change. */
	tk_set_flg(flg_obstacle, bit);
	tk_clr_flg(flg_obstacle, (UINT)~(S5_FLG_ALL & ~bit));
}

/* Worst-case time from an object appearing to the motors being told to
   stop: the median needs a 2nd close reading (2 ping periods), plus the
   measurement and decision, plus Motor Control's loop.  Exported (test). */
EXPORT UW s5_stop_latency_ms(void)
{
	/* Pings start on a fixed schedule, so a slow "out of range" ping does
	   not delay the next one: only the measurement of a REAL echo counts. */
	return 2 * s5_timing.period_ms_max
	       + (s5_timing.meas_valid_us_max + s5_timing.decide_us_max + 999) / 1000
	       + S5_MOTOR_CHECK_MS;
}

/* Recommended S5_STOP_CM from the measured latency (A15). */
EXPORT UW s5_stop_cm_needed(void)
{
	return (S5_CALC_SPEED_CMS * s5_stop_latency_ms() + 999) / 1000
	       + S5_CALC_BRAKE_CM + S5_CALC_OFFSET_CM + S5_CALC_MARGIN_CM;
}

LOCAL void timing_report(void)
{
	UW lat = s5_stop_latency_ms();
	UW need = s5_stop_cm_needed();

	diagnostic_send(&(RobotDiagnostic){.kind = DIAG_US_TIMING,
		.data.value = {(W)s5_timing.pings, (W)s5_timing.meas_us_max,
			(W)s5_timing.meas_valid_us_max, (W)s5_timing.period_ms_max,
			(W)s5_timing.valid_gap_ms_max, (W)s5_timing.decide_us_max,
			(W)lat, (W)need}});
}

EXPORT void us_task(INT stacd, void *exinf)
{
	US_READING	r;
	ER		er;
	ER		last_er = E_OK;
	UW		err_run = 0, print_div = 0;
	UH		code, filt = S5_DIST_BAD;
	UB		err;
	UB		state = S5_ST_INIT, new_state;
	UW		clear_run = 0;
	SYSTIM		now;
	UW		last_valid_ms, last_start_ms = 0, last_report_ms;
	UH		win[S5_MEDIAN_LEN];
	UW		win_n = 0, win_i = 0;
	UW		t_start_us, t_end_us, us;
	BOOL		skip_period = FALSE;
	UW		next_ms;
	INT		wait;

	(void)stacd; (void)exinf;

#if !S5_USE_SCAN
	/* Disabling scans must also stop servo signalling, not merely leave
	   the input floating or keep a previous centre-hold PWM running.
	   Select SIO LOW on this pin only; do not disable/reset shared PWM. */
	gpio_set_val(S5_SERVO_PIN, 0);
	gpio_set_pin(S5_SERVO_PIN, GPIO_MODE_OUT);
#if !ROBOT_ULTRASONIC_DEBUG_ONLY && !ROBOT_STRAIGHT_TEST
	tm_printf((UB*)"scan: disabled -- servo GP%d held LOW (no PWM)\n", S5_SERVO_PIN);
#endif
#endif
	er = us_init();
	while (er < E_OK) {
		/* repeat, so it is seen even if the terminal connects late */
		tm_printf((UB*)"ultrasonic: init failed: %s\n", us_err_str(er));
		set_state_flag(S5_ST_FAULT);
		publish(S5_DIST_BAD, S5_ST_FAULT, s5_err_code(er), 0, 0);
		tk_dly_tsk(1000);
		er = us_init();
	}
	if (s5_beep_start() < E_OK) {
		tm_printf((UB*)"ultrasonic: beep not started\n");
	}
	tm_printf((UB*)"ultrasonic: HC-SR04 ready  Trig=GP%d  Echo=GP%d  stop<=%dcm  median of %d\n",
		  S5_US_TRIG_PIN, S5_US_ECHO_PIN, S5_STOP_CM, S5_MEDIAN_LEN);

#if S5_USE_SCAN
	if (servo_init() < E_OK) {
		tm_printf((UB*)"scan: servo init failed on GP%d -- scanning off\n", S5_SERVO_PIN);
	} else {
		servo_ok = TRUE;
		/* Initial centring happens before range readiness permits driving.
		 * Keep the output quiet thereafter except inside a stopped scan. */
		servo_off();
		tm_printf((UB*)"scan: servo GP%d ready, idle pulses OFF, sweep %d..%d deg\n",
			  S5_SERVO_PIN, S5_SERVO_DEG_MIN, S5_SERVO_DEG_MAX);
#if S5_SCAN_STARTUP
		do_scan("startup check");
#endif
	}
#endif

	tk_get_tim(&now);
	last_valid_ms  = now.lo;
	last_report_ms = now.lo;
	next_ms        = now.lo;
	s5_ready = TRUE;

	while (1) {
		/* --- 1. measure (timed) --- */
		tk_get_tim(&now);
		if (s5_timing.pings > 0 && !skip_period &&
		    (UW)(now.lo - last_start_ms) > s5_timing.period_ms_max) {
			s5_timing.period_ms_max = (UW)(now.lo - last_start_ms);
		}
		last_start_ms = now.lo;
		skip_period = FALSE;

		r.pulse_us = 0;
		r.rise_us  = 0;
		r.dist_mm  = 0;
		t_start_us = us_time_us();
		BOOL pivot_ping = robot_uturn_pivot_active();
		er = us_measure(&r);
		pivot_ping = pivot_ping || robot_uturn_pivot_active(); /* ping straddling a turn is off-axis too */
		t_end_us = us_time_us();
		us = (UW)(t_end_us - t_start_us);
		s5_timing.pings++;
		s5_timing.meas_us_last = us;
		if (us > s5_timing.meas_us_max) {
			s5_timing.meas_us_max = us;
		}

		if (er == US_OK && us > s5_timing.meas_valid_us_max) {
			s5_timing.meas_valid_us_max = us;
		}

		tk_get_tim(&now);
		code = s5_dist_code(er, r.dist_mm);
		err  = s5_err_code(er);

		/* --- 2. filter + decide --- */
		new_state = state;
		if (code == S5_DIST_BAD) {
			/* A malformed/sub-minimum pulse could also be a dangerously
			   close target. Do not keep driving on the previous CLEAR:
			   stop immediately, then require healthy recovery data. */
			if (er == US_ERR_GLITCH ||
			    (UW)(now.lo - last_valid_ms) >= S5_FAULT_MS) {
				new_state = S5_ST_FAULT;
				win_n = 0;		/* old readings are stale now */
				win_i = 0;		/* refill the prefix used by median */
			}
			clear_run = 0;			/* never move towards CLEAR */
		} else if (pivot_ping) {
			/* Healthy side echo: report its distance without declaring either a
			 * forward obstacle (which starts a servo scan) or a clear path. */
			last_valid_ms = now.lo;
			filt = code;
			new_state = S5_ST_PIVOT;
			win_n = win_i = clear_run = 0;
		} else {
			if ((UW)(now.lo - last_valid_ms) > s5_timing.valid_gap_ms_max) {
				s5_timing.valid_gap_ms_max = (UW)(now.lo - last_valid_ms);
			}
			last_valid_ms = now.lo;

			win[win_i] = code;
			win_i = (win_i + 1) % S5_MEDIAN_LEN;
			if (win_n < S5_MEDIAN_LEN) {
				win_n++;
			}
			filt = s5_median(win, win_n);

			if (filt <= S5_STOP_CM) {
				new_state = S5_ST_BLOCKED;
				clear_run = 0;
			} else if (filt > S5_CLEAR_CM) {
				if (++clear_run >= S5_CLEAR_COUNT) {
					new_state = S5_ST_CLEAR;
				}
			} else {
				/* hysteresis band: keep CLEAR/BLOCKED as is,
				   but never stay in INIT/FAULT on a close object */
				clear_run = 0;
				if (state == S5_ST_INIT || state == S5_ST_FAULT || state == S5_ST_PIVOT) {
					new_state = S5_ST_BLOCKED;
				}
			}
		}

		/* --- 3. publish: data first, then the flag --- */
		publish((code == S5_DIST_BAD) ? S5_DIST_BAD : filt,
			new_state, err, (er == US_OK) ? r.pulse_us : 0, now.lo);
		if (new_state != state) {
			set_state_flag(new_state);
		}
		us = (UW)(us_time_us() - t_end_us);
		if (us > s5_timing.decide_us_max) {
			s5_timing.decide_us_max = us;
		}

		/* --- 4. report the change, beep --- */
		if (new_state != state) {
			diagnostic_send(&(RobotDiagnostic){.kind = DIAG_US_CHANGE,
				.data.value = {state, new_state, filt, code,
					(W)r.rise_us, (W)r.pulse_us, err}});
			if (new_state == S5_ST_BLOCKED) {
				s5_beep(1);
			} else if (new_state == S5_ST_CLEAR && state == S5_ST_BLOCKED) {
				s5_beep(2);
			}
			state = new_state;
#if S5_USE_SCAN && S5_SCAN_ON_BLOCK && !ROBOT_MOTION_TEST
			/* While the motor task drives around an obstacle, the sensor
			 * sees things beside the car: never scan then (the bypass
			 * pauses on BLOCKED itself). Rescan below once it ends. */
			if (state == S5_ST_BLOCKED && !robot_bypass_active()) {
				/* flg_obstacle stays BLOCKED during the scan (safe) */
				do_scan("obstacle");
				/* Never mix off-axis/old forward samples with post-scan data. */
				win_n = 0;
				win_i = 0;
				clear_run = 0;
				tk_get_tim(&now);
				last_valid_ms = now.lo;	/* scan time is not a sensor gap */
				skip_period = TRUE;	/* nor a slow ping (A15 stats) */
				next_ms = now.lo;	/* restart the ping schedule */
			}
#endif
		}
#if S5_USE_SCAN && S5_SCAN_ON_BLOCK && !ROBOT_MOTION_TEST
		{
			/* Bypass ended (done or aborted) with the path still blocked:
			 * there is no new BLOCKED transition, so scan again here to
			 * get a fresh decision from the new position. */
			static BOOL bypass_was_active;
			static UW rescans;
			BOOL bp = robot_bypass_active();
			const char *again = NULL;

			if (state != S5_ST_BLOCKED) {
				rescans = 0;		/* new blocked episode next time */
			} else if (bypass_was_active && !bp) {
				again = "after bypass";
			} else if (!bp && servo_ok && obstacle_scan_count > 0 &&
				   scan_buf.side == S5_SIDE_NONE &&
				   rescans < S5_SCAN_RESCAN_MAX &&
				   (UW)(now.lo - last_scan_ms) >= S5_SCAN_RESCAN_MS) {
				/* Last decision was "stay" and the path is still
				 * blocked: look again rather than wait forever. */
				++rescans;
				again = "still blocked";
			}
			if (again != NULL) {
				do_scan(again);
				win_n = 0;
				win_i = 0;
				clear_run = 0;
				tk_get_tim(&now);
				last_valid_ms = now.lo;
				skip_period = TRUE;
				next_ms = now.lo;
			}
			bypass_was_active = bp;
		}
#endif

		/* --- 5. debug output --- */
		if (er == US_OK) {
			s5_last_mm = r.dist_mm;
			s5_ok_count++;
			err_run = 0;
			if (state != S5_ST_CLEAR && clear_run > 0) {
				/* show every reading of the BLOCKED -> CLEAR count */
				print_div = 0;
				diagnostic_send(&(RobotDiagnostic){.kind = DIAG_US_SAMPLE,
					.data.value = {(W)r.dist_mm, filt, state, (W)r.rise_us,
						(W)r.pulse_us, (W)clear_run}});
			} else if (++print_div >= 5) {	/* 2 lines per second */
				print_div = 0;
				diagnostic_send(&(RobotDiagnostic){.kind = DIAG_US_SAMPLE,
					.data.value = {(W)r.dist_mm, filt, state, (W)r.rise_us,
						(W)r.pulse_us, (W)clear_run}});
			}
		} else {
			s5_err_count++;
			/* when the error starts, then once per second */
			if (er != last_er || ++err_run >= 1000 / S5_US_PERIOD_MS) {
				diagnostic_send(&(RobotDiagnostic){.kind = DIAG_US_ERROR,
					.data.value = {er, code, gpio_get_val(S5_US_ECHO_PIN),
						(W)r.rise_us, (W)r.pulse_us, (W)s5_ok_count, (W)s5_err_count}});
				err_run = 0;
			}
		}
		last_er = er;

		if ((UW)(now.lo - last_report_ms) >= S5_TIMING_REPORT_MS) {
			last_report_ms = now.lo;
			timing_report();
		}

		/* Fixed-rate schedule: the next ping starts S5_US_PERIOD_MS after
		   this one STARTED, however long measuring and printing took.
		   (The old "work, then sleep 70" gave ~120 ms periods.)  The
		   kernel tick is 10 ms (config.h), so expect up to +10 ms jitter. */
		next_ms += S5_US_PERIOD_MS;
		tk_get_tim(&now);
		wait = (INT)(next_ms - now.lo);
		if (wait < 0) {
			next_ms = now.lo;	/* fell behind: don't try to catch up */
			wait = 0;
		}
		if ((UW)(now.lo + wait - last_start_ms) < 60) {
			wait = (INT)(60 - (now.lo - last_start_ms));	/* datasheet gap */
		}
		tk_dly_tsk((wait > 0) ? wait : 1);
	}
}
