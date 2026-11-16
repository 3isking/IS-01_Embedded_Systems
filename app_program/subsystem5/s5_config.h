/*
 *	s5_config.h
 *	Subsystem 5 -- Obstacle Detection: ALL SETTINGS IN ONE PLACE.
 *
 *	Change pins, switch features on/off and tune values HERE only.
 *	Every other subsystem-5 file reads these; none of them defines its own.
 *	After editing: Ctrl+Shift+B (Pico: Build), then flash.
 */

#ifndef S5_CONFIG_H
#define S5_CONFIG_H

/* =====================================================================
 *  1. PINS
 *     S5_BENCH  0 = TEAM ROBOT (Robo Pico)  -- commit/push with 0
 *               1 = MY BENCH BOARD (Maker Pi Pico) -- local testing only
 *     With 0 the build checks Trig/Echo against robot_config.h.
 * ===================================================================== */
#define S5_BENCH		1

#if S5_BENCH == 0		/* --- team robot: Robo Pico, Week 6 pin table --- */
#define S5_US_TRIG_PIN		6	/* Trig                              */
#define S5_US_ECHO_PIN		7	/* Echo, via 10k/15k divider          */
#define S5_SERVO_PIN		15	/* servo header                       */
#define S5_BUZZER_PIN		22	/* on-board buzzer                    */
#else				/* --- my bench: Maker Pi Pico --------------------- */
#define S5_US_TRIG_PIN		0	/* Grove 1 WHITE wire                 */
#define S5_US_ECHO_PIN		1	/* Grove 1 YELLOW wire                */
#define S5_SERVO_PIN		12	/* ESP-01 socket "GP16"               */
#define S5_BUZZER_PIN		18	/* on-board "BUZZER GP18"             */
#endif

/* Notes
   - Trig/Echo swapped = "no echo pulse" error: swap the two numbers.
   - GP0/GP1 cannot be used with CRASH_REPORT=1 or CONSOLE=uart.
   - Servo: orange = signal, red = 5 V (3V3 = weak bench test only),
     brown = GND.  On the Maker Pi Pico, no micro SD card (GP15 shares it).
   - Claim every pin in TEAM.md section 2. */

/* =====================================================================
 *  2. FEATURES ON / OFF          1 = on, 0 = off
 * ===================================================================== */
#define S5_BEEP			0	/* 1 beep BLOCKED, 2 beeps CLEAR (beep.c).
					   0 = integrated robot: the report
					   baseline has no buzzer             */
#define S5_USE_SCAN		1	/* servo width scan while motors held stopped */
#define S5_SCAN_STARTUP		0	/* no power-up sweep during drive test */
#define S5_SCAN_ON_BLOCK	1	/* waits for motor zero-duty acknowledgement */
#define S5_SCAN_STOP_TIMEOUT_MS 500u
#define S5_SCAN_STOP_SETTLE_MS 200u /* allow coast-down; not encoder confirmation */
#define S5_ECHO_IRQ		1	/* 1 = Echo by interrupt, 0 = polling  */

/* =====================================================================
 *  3. OBSTACLE DECISION
 * ===================================================================== */
#define S5_STOP_CM		25	/* filtered reading <=25 cm -> BLOCKED + scan; verify braking distance */
#define S5_CLEAR_CM		30	/* resume only above 30 cm: retain 5 cm hysteresis */
#define S5_CLEAR_COUNT		3	/* ... this many pings in a row -> CLEAR */
#define S5_FAULT_MS		300	/* no valid reading this long -> FAULT */
#define S5_MEDIAN_LEN		3	/* median of last N readings (1 = off) */

/* =====================================================================
 *  4. SENSOR TIMING
 * ===================================================================== */
#define S5_US_PERIOD_MS		70	/* ping interval, >= 60.  70 keeps the
					   worst detect->stop under 200 ms    */
#define S5_US_MIN_RANGE_MM	20	/* below sensor spec: BAD, never CLEAR */
#define S5_US_MAX_RANGE_MM	3000	/* farther = "nothing in range"        */
#define S5_US_RISE_TIMEOUT_US	5000	/* trigger -> Echo high, normally 0.5 ms */

/* =====================================================================
 *  5. STOP-DISTANCE CALCULATOR (A15)   -- printed every 5 s
 *     stop >= speed x worst latency + braking + offset + margin
 * ===================================================================== */
#define S5_CALC_SPEED_CMS	20	/* FR2 top speed, cm/s                 */
#define S5_CALC_BRAKE_CM	5	/* PLACEHOLDER: Buddy 2's braking dist */
#define S5_CALC_OFFSET_CM	0	/* sensor face to front bumper         */
#define S5_CALC_MARGIN_CM	5	/* FR9: stop >= 5 cm away              */
#define S5_STOP_BUDGET_MS	200	/* Tribunal 1 test limit               */
#define S5_MOTOR_CHECK_MS	10	/* Motor Control loop (Week 6)         */
#define S5_TIMING_REPORT_MS	30000	/* infrequent timing diagnostics       */

/* =====================================================================
 *  6. SERVO CALIBRATION (A15)
 * ===================================================================== */
#define S5_SERVO_US_CENTER	1400	/* not straight ahead at 0? tune this  */
#define S5_SERVO_US_PER_DEG	11	/* +30 deg not 30 deg? tune this       */
#define S5_SERVO_REVERSED	1	/* sweeps RIGHT first? set to 1.  Was 0:
					   scan was mirrored, so the bypass
					   picked the blocked side             */
#define S5_SERVO_DEG_MIN	(-40)	/* scan limits, left = negative        */
#define S5_SERVO_DEG_MAX	40
#define S5_SERVO_SETTLE_MS	60	/* faster settling per 10 deg; verify on hardware */
#define S5_SERVO_FIRST_MS	250	/* longest wait (big moves)            */
#define S5_SERVO_US_MIN		700	/* hard pulse limits: protect the servo */
#define S5_SERVO_US_MAX		2300

/* =====================================================================
 *  7. SCAN + BYPASS (FR8, FR9)
 * ===================================================================== */
#define S5_CAR_WIDTH_CM		15	/* PLACEHOLDER: measure your car       */
#define S5_BYPASS_CLEAR_CM	5	/* FR9: >= 5 cm each side              */
#define S5_BEAM_HALF_DEG	17	/* beam correction, CALIBRATED 26/10:
					   9 cm box @30 cm read 23 cm with 8;
					   17 gives 8.9 cm (A14)              */
#define S5_WIDTH_MARGIN_CM	3	/* added to width: errs wider.  3 keeps
					   results mid-way in FR8 +5/-2       */
#define S5_SCAN_STEP_DEG	10	/* coarse step                         */
#define S5_SCAN_FINE_DEG	3	/* fine step at the edges              */
#define S5_SCAN_PINGS		2	/* 2 pings per angle: a point is BAD only if both
					   fail, so far fewer scans come out invalid */
#define S5_SCAN_MIN_GOOD_PCT	50	/* scan valid with >= 50% good points (was 2/3) */
#define S5_SCAN_POINTS_LOG	1	/* 1-2 serial lines of raw scan points per scan */
#define S5_SCAN_RESCAN_MS	1500u	/* still BLOCKED this long after a NONE: rescan */
#define S5_SCAN_RESCAN_MAX	3	/* rescans per blocked episode */
#define S5_SCAN_OBJ_MAX_CM	60	/* nothing nearer in the path = no obstacle */
#define S5_SCAN_DEPTH_CM	15	/* returns within closest + this = same object */
#define S5_SCAN_CORRIDOR_CM	40	/* look this far past it for side walls */
#define S5_SCAN_GAP_CM		10	/* points farther apart = separate objects */

/* =====================================================================
 *  8. BUZZER + TASK PRIORITIES
 * ===================================================================== */
#define S5_BUZZER_HZ		2700	/* piezo resonance: loudest            */
#define S5_BEEP_ON_MS		120
#define S5_BEEP_GAP_MS		100
#define S5_PRI_US		16	/* Week 6 rank P3 (1 = most important) */
#define S5_PRI_BEEP		17	/* below us_task                       */

#endif /* S5_CONFIG_H */
