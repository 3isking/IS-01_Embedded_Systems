#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* Integration defaults. Review docs/ROBOT_INTEGRATION.md BEFORE enabling drive.
 * TEST=1 always inhibits motor output, regardless of this setting.
 * Enabling drive arms automatically after calibration + healthy startup dwell;
 * a local power/reset starts a new run. Normal builds have no remote input. */
/* Temporary stationary HC-SR04 debug session. Only subsystem 5 is started.
 * Set this to 0 to restore integrated startup; drive stays separately inhibited. */
#define ROBOT_ULTRASONIC_DEBUG_ONLY 0
/* Temporary no-line test: motor + ultrasonic only, equal forward duty.
 * Set 0 to restore line-following. Ultrasonic protection must remain enabled. */
#ifndef ROBOT_STRAIGHT_TEST
#define ROBOT_STRAIGHT_TEST 0
#endif
/* Temporary hand-rotation encoder calibration: no motor or sensor tasks.
 * Reset the board to zero counts. Set 0 to restore normal operation. */
#define ROBOT_ENCODER_CALIBRATION 0
/* WHEELS LIFTED ONLY: LEFT, RIGHT, BOTH 16/16, then BOTH 16/20 diagnostic.
 * GP20 is hold-to-run; no navigation/range protection runs in this mode.
 * Restore 0 for normal navigation. Signal-pair swap is metadata, NOT pin remapping. */
#define ROBOT_ENCODER_POWER_TEST 0
#define ROBOT_ENCODER_TEST_PAIRS_SWAPPED 0
#if ROBOT_ENCODER_TEST_PAIRS_SWAPPED != 0 && ROBOT_ENCODER_TEST_PAIRS_SWAPPED != 1
#error "ROBOT_ENCODER_TEST_PAIRS_SWAPPED must be 0 or 1"
#endif
/* Optional one-shot GP20-armed validation. 0 restores line following with
 * encoder feedback; distance/angle and feedback tuning live in motor_config.h. */
#define ROBOT_MOTION_TEST 0
#define ROBOT_DRIVE_ENABLE 1
/* Serial movement-debug profile; 0 restores all serial categories.
 * Does not change sensor operation, safety checks or MQTT logging. */
/* 1 Hz "NAV:" status lines (mode, wait reason, duty, stops, IR/range ages).
 * 0 = silent for debugging; robot behaviour, telemetry and every other serial
 * category (BYPASS:, DECISION:, WIDTH:, faults) are unchanged. */
#ifndef ROBOT_NAV_LOG
#define ROBOT_NAV_LOG 0
#endif
#ifndef ROBOT_MOVEMENT_SERIAL_ONLY
#define ROBOT_MOVEMENT_SERIAL_ONLY 0
#endif
/* Encoder feedback restored: 1 enables sync trim and invalid-feedback,
 * stall and wrong-direction stops. 0 is a temporary open-loop bypass only;
 * it does not repair faulty encoders. TEST=1 always inhibits PWM. */
#ifndef ROBOT_ENCODER_FEEDBACK_ENABLE
#define ROBOT_ENCODER_FEEDBACK_ENABLE 1
#endif
#if ROBOT_ENCODER_FEEDBACK_ENABLE != 0 && ROBOT_ENCODER_FEEDBACK_ENABLE != 1
#error "ROBOT_ENCODER_FEEDBACK_ENABLE must be 0 or 1"
#endif
#if ROBOT_MOTION_TEST && !ROBOT_ENCODER_FEEDBACK_ENABLE
#error "Distance/angle motion test requires encoder feedback; restore ROBOT_ENCODER_FEEDBACK_ENABLE=1"
#endif
/* TEMPORARY TEST BYPASS: 0 logs range but disables ALL ultrasonic motion
 * inhibits (startup, obstacle, stale data and faults). Restore 1 to protect
 * against obstacles. Other sensor/motor/system protections stay enabled. */
#ifndef ROBOT_ULTRASONIC_STOP_ENABLE
#define ROBOT_ULTRASONIC_STOP_ENABLE 1
#endif
#if ROBOT_STRAIGHT_TEST && !ROBOT_ULTRASONIC_STOP_ENABLE
#error "Straight test requires ultrasonic stop protection"
#endif
#define ROBOT_START_DWELL_MS 500u
#define ROBOT_SENSOR_RECOVERY_MS 1000u /* continuous healthy line + clear range */
#define ROBOT_SENSOR_RECOVERY_SAMPLES 3u /* distinct range updates, not loop ticks */
#define ROBOT_MOTOR_PERIOD_MS 10u
#define ROBOT_LINE_PERIOD_MS 2u /* nominal 500 Hz IR/barcode; motor loop stays 10 ms */
#ifndef ROBOT_BARCODE_DEBUG
#define ROBOT_BARCODE_DEBUG 1 /* buffered sensor, edge and decoder diagnostics */
#endif
#define ROBOT_BARCODE_STATUS_MS 500u /* live raw/min/max even with no edges */
#ifndef ROBOT_BARCODE_ADC_STREAM
/* Publish GP28's raw ADC (averaged to 250 Hz) on robot/IS01/barcode/adc so the
 * dashboard can find narrow bars too weak for the thresholds below. */
#define ROBOT_BARCODE_ADC_STREAM 1
#endif
/* GP28 ONLY: normalised 0=white, 1000=black. A smaller hysteresis band
 * detects weaker black bars and returns to white sooner in narrow gaps.
 * GP26/GP27 steering thresholds and all Code 39 checks stay unchanged. */
#define ROBOT_BARCODE_BLACK_LEVEL 550 /* was 600: enter black more readily */
#define ROBOT_BARCODE_WHITE_LEVEL 500 /* was 400: leave black more readily */
/* GP28's sideways distance (mm) from the robot's centreline, i.e. from the
 * point midway between the two drive wheels. Positive: toward the wheel whose
 * encoder is on GP16/GP17 (right_count); negative: toward GP4/GP5. 0: centred.
 * Line following keeps turning the robot, which moves an off-centre GP28
 * forward and back by offset x heading change. Measured from the wheel sum
 * alone, that stretches one part of a card and squashes another (the P card
 * failures). Uses the turn calibration in motor_config.h. If unsure of the
 * sign, try both: the wrong sign doubles the error instead of removing it. */
#ifndef ROBOT_BARCODE_SENSOR_OFFSET_MM
#define ROBOT_BARCODE_SENSOR_OFFSET_MM 0
#endif
/* Route frames come from the on-robot decoder (subsystem3/barcode_decode.h):
 * wheel distance, peak/edge detection, no fixed thresholds. The levels above
 * only drive the diagnostic timing stream (robot/IS01/barcode/raw). */
/* 1: if no normal fit confirms, accept the Pico's best ranked letter as the
 * final read (including for routing). 0: report that guess as advisory only. */
#ifndef ROBOT_BARCODE_GUESS_AS_FINAL
#define ROBOT_BARCODE_GUESS_AS_FINAL 1
#endif
#if ROBOT_BARCODE_GUESS_AS_FINAL != 0 && ROBOT_BARCODE_GUESS_AS_FINAL != 1
#error "ROBOT_BARCODE_GUESS_AS_FINAL must be 0 or 1"
#endif
#ifndef ROBOT_BARCODE_ROUTE_ENABLE
#define ROBOT_BARCODE_ROUTE_ENABLE 1 /* mapping: config/barcode_routes.def */
#endif
#ifndef APP_IR_JUNCTION
#define APP_IR_JUNCTION 0 /* 1 left, 2 right, 3 U-turn; set by IR_JUNCTION */
#endif
#define ROBOT_JUNCTION_READY (ROBOT_ENCODER_FEEDBACK_ENABLE && ROBOT_ULTRASONIC_STOP_ENABLE && \
    !ROBOT_STRAIGHT_TEST && !ROBOT_MOTION_TEST && !ROBOT_ULTRASONIC_DEBUG_ONLY && \
    !ROBOT_ENCODER_POWER_TEST && !ROBOT_ENCODER_CALIBRATION)
#if APP_IR_JUNCTION && (!ROBOT_JUNCTION_READY || !ROBOT_DRIVE_ENABLE || APP_TEST || \
                       APP_IR_JUNCTION < 1 || APP_IR_JUNCTION > 3)
#error "One-shot IR junction test requires normal motor/sensor tasks, encoders and obstacle stops"
#endif
#define ROBOT_BARCODE_ROUTE_AVAILABLE (ROBOT_BARCODE_ROUTE_ENABLE && ROBOT_JUNCTION_READY && !APP_IR_JUNCTION)
/* The no-card action and letter mappings are both set in config/barcode_routes.def. */
#define ROBOT_JUNCTION_AVAILABLE ROBOT_JUNCTION_READY
/* GP26/27 detect a junction ahead of the axle. Measure this offset on the
 * robot before track tests. FORWARD travels extra to clear the marking. */
#define ROBOT_ROUTE_ENTRY_MM 70
#define ROBOT_ROUTE_EXIT_MM 30
#define ROBOT_ROUTE_TURN_DUTY 24 /* junction pivots only, percent PWM */
/* Coarse pivot clears the incoming tape before IR looks for the chosen branch.
 * The U-turn slows near the return line and coasts without extra powered overshoot. */
#define ROBOT_LEFT_ALIGN_START_MDEG 55000
#define ROBOT_LEFT_ALIGN_LIMIT_MDEG 125000
/* Nominal encoder angles: look for an early return after the side arm,
 * but leave enough travel to reach the ordinary 180-degree return. */
#define ROBOT_UTURN_ALIGN_START_MDEG 115000
#define ROBOT_UTURN_ALIGN_LIMIT_MDEG 188000 /* total travel, not an extra sweep */
#define ROBOT_UTURN_ALIGN_DUTY 16
#define ROBOT_BRANCH_ALIGN_DUTY 18 /* left/right 90-degree turns */
#define ROBOT_LEFT_OVERSHOOT_MDEG 4000 /* left turn only, after IR confirms tape */
#define ROBOT_LEFT_OVERSHOOT_DUTY 15
/* Forward arcs after alignment: outer wheel travel, not chassis distance. */
#define ROBOT_UTURN_WIGGLE_MM 16   /* right, then twice this distance left across centre */
#define ROBOT_UTURN_WIGGLE_DUTY 16
#define ROBOT_UTURN_WIGGLE_MS 1800u /* total deadline for both arcs together */
#define ROBOT_ROUTE_ENTRY_TIMEOUT_MS 6000u
#define ROBOT_ROUTE_TURN_TIMEOUT_MS 10000u
#define ROBOT_ROUTE_SETTLE_MS 120u
#define ROBOT_ROUTE_SETTLE_MAX_MS 1000u
#define ROBOT_LINE_MAX_AGE_MS 60u
#define ROBOT_RANGE_MAX_AGE_MS 350u /* >= S5_FAULT_MS (300 ms) + loop margin */
#define ROBOT_LINE_LOSS_MS 300u
#define ROBOT_CONTROL_MAX_GAP_MS 30u
/* Low-speed test profile. PWM percent is NOT a measured speed.
 * Recheck obstacle stopping distance on hardware after increasing duty. */
#define ROBOT_BASE_DUTY 16 /* normal forward PWM percent */
#define ROBOT_HIGH_HUMP_DUTY 90 /* full configured hump assist, applied on the first qualifying tick */
#define ROBOT_HIGH_HUMP_ENTER_MM 10 /* calibrated 1 cm reference */
#define ROBOT_HIGH_HUMP_DROP_MM 2 /* drop from this hump's peak; ignore 1 mm quantisation */
#define ROBOT_STEER_DUTY 12 /* proportional trim; reduced from 16 (<60% black) */
#define ROBOT_SHARP_OUTER_DUTY 24 /* outer wheel on steep bend; reduced from 30 */
#define ROBOT_SHARP_BOOST_MAX 2 /* sustained bend peaks at 26%, previously 33% */
/* Slower drive profile, retaining the latest local drive-test tuning. */
#define ROBOT_STEER_MIN_DUTY 12 /* minimum trim must not exceed ROBOT_STEER_DUTY */
#define ROBOT_SHARP_ERROR 300 /* engage tight pivot at 30% differential, not 60% */
#define ROBOT_IR_JUNCTION_LEVEL 300 /* each steering sensor >= 30% of its white-to-black span */
#define ROBOT_IR_JUNCTION_OBSERVE_MS 150u /* give a new steering correction time to resolve */
#define ROBOT_IR_FIRST_BLACK_GRACE_MS 30u /* minimum straight time from the first actual black sensor */
#define ROBOT_IR_JUNCTION_HOLD_MS 40u /* retain brief matches beyond a 30 ms motor gap */
/* Normal drive executes the queued instruction, or a U-turn if none. Set 1
 * to retain the entry-and-hold profile. Do not pivot in open-loop builds. */
#ifndef ROBOT_JUNCTION_STOP_ONLY
#define ROBOT_JUNCTION_STOP_ONLY (!ROBOT_JUNCTION_READY)
#endif
#define ROBOT_CROSSING_MAX_MS 250u /* route mode only: cap for an uncommanded crossing */
#define ROBOT_SHARP_INNER_DUTY 0 /* inner wheel 0% on steep bend for tight pivot */
#define ROBOT_STEER_DIRECTION (-1) /* -1 reverses turn side to match M1/M2 & IR wiring */
/* Lowest PWM percent that reliably turns a wheel on the floor. Steering duty
 * below this is commanded as 0 instead: a wheel "driven" at e.g. 4% does not
 * turn, so the encoder stall check (MOTOR_ENCODER_STALL_MS) latched a motor
 * fault on sustained gentle corrections. Physical motion is unchanged; only
 * the false stall is removed. Re-measure on hardware and adjust if needed. */
#define ROBOT_MIN_MOVING_DUTY 10
/* TEMPORARY bench override: accept any nonzero calibration contrast.
 * Noisy/weak sensors can steer incorrectly. Restore 200 after debugging.
 * Keep at least 1 to prevent division by zero in robot_line_classify(). */
#define ROBOT_MIN_IR_CONTRAST 1
/* No tested hump limit yet. Zero disables this optional measurement-based stop.
 * Hump calibration is stored in subsystem4/terrain_config.h (rest, 10/23 mm
 * ramp references). Encoder travel is not used for height. */
#define ROBOT_MAX_HUMP_MM 0

/* Obstacle bypass (FR9/FR10): after a scan picks LEFT/RIGHT, drive around the
 * obstacle using encoder counts, then search for the line and resume following.
 * Needs encoder feedback. 0 = scan + decide only, robot stays in OBSTACLE_HOLD.
 * Forward legs still stop on BLOCKED; any fault aborts to zero duty. */
#ifndef ROBOT_BYPASS_ENABLE
#define ROBOT_BYPASS_ENABLE (ROBOT_ENCODER_FEEDBACK_ENABLE && !APP_IR_JUNCTION)
#endif
#define ROBOT_BYPASS_ANGLE_MDEG 45000      /* pivot angle: 30, 45 or 60 deg */
#define ROBOT_BYPASS_DUTY 16               /* forward legs (percent) */
#define ROBOT_BYPASS_PIVOT_DUTY 18         /* in-place pivots need more torque */
#define ROBOT_BYPASS_US_TO_AXLE_MM 100     /* PLACEHOLDER: ultrasonic face back to the wheel axle */
/* Where the car turns back toward the line, relative to the obstacle's far
 * side (as estimated: front distance + width used as depth). Positive = axle
 * goes this far past it; negative = turn in this much earlier. Was 30: the
 * car ran too far ahead before converging. Too negative and the front corner
 * can clip the obstacle on the turn-in (the forward sensor does not see it). */
#define ROBOT_BYPASS_MARGIN_MM (-70)
#define ROBOT_BYPASS_DEFAULT_DEPTH_CM 10   /* obstacle depth if width unknown */
#define ROBOT_BYPASS_MIN_PASS_MM 100
#define ROBOT_BYPASS_MIN_SHIFT_CM 5        /* sideways move is clamped to MIN..MAX */
#define ROBOT_BYPASS_MAX_SHIFT_CM 40
#define ROBOT_BYPASS_SEARCH_MM 200         /* extra line search beyond the planned return */
#define ROBOT_BYPASS_LINE_ERROR 500        /* |line error| this large = a sensor is on black */
#define ROBOT_BYPASS_SENSOR_TO_AXLE_MM 70  /* PLACEHOLDER: GP26/GP27 IR sensors ahead of the wheel axle.
                                              Measure it: too short -> ends beside the line */
#define ROBOT_BYPASS_ALIGN_EXTRA_MDEG 30000 /* align pivots up to ANGLE + this looking for the tape */
#define ROBOT_BYPASS_BLOCKED_MAX_MS 2000u  /* forward leg BLOCKED this long -> abort */
#define ROBOT_BYPASS_PHASE_TIMEOUT_MS 6000u /* pivots; legs add length at MIN_SPEED */
#define ROBOT_BYPASS_MIN_SPEED_MM_S 20     /* slowest believable leg speed */
#define ROBOT_BYPASS_FRESH_WAIT_MS 1000u  /* wait for a fresh forward ping after the scan */
/* Stopped pause between phases. A pivot reverses a wheel: without the pause
 * the wheel is still coasting the old way when the next phase starts, which
 * reads as "wheel wrong direction" (abort after the first turn) and puts the
 * coast into the next leg's distance. Extended up to MAX while counts change. */
#define ROBOT_BYPASS_SETTLE_MS 200u
#define ROBOT_BYPASS_SETTLE_MAX_MS 1000u
#define ROBOT_BYPASS_DECISION_MAX_AGE_MS 1500u /* only act on a fresh scan decision */
#define ROBOT_BYPASS_MAX_ATTEMPTS 3u       /* consecutive failed bypasses, then stay */
#if ROBOT_BYPASS_ENABLE && !ROBOT_ENCODER_FEEDBACK_ENABLE
#error "Obstacle bypass measures its path with encoders: enable ROBOT_ENCODER_FEEDBACK_ENABLE or set ROBOT_BYPASS_ENABLE 0"
#endif
#if ROBOT_BYPASS_ENABLE && (ROBOT_BYPASS_DUTY < ROBOT_MIN_MOVING_DUTY || ROBOT_BYPASS_PIVOT_DUTY < ROBOT_MIN_MOVING_DUTY)
#error "Bypass duty below ROBOT_MIN_MOVING_DUTY would stall"
#endif

/* Report section 2: Robo Pico wiring authority (NOT Maker Pi Pico bench wiring).
 * GP28 battery-sense link MUST be disconnected before connecting barcode IR.
 * Echo MUST be level-shifted to <=3.3 V. Servo/encoders are reserved, not driven. */
/* Legacy pin names: GP28 is barcode-only. GP26 is LEFT of the steering
 * line, GP27 is RIGHT. Both white -> forward; either black -> turn toward
 * that sensor; both black -> measured entry and selected route (see ROBOT_JUNCTION_DEFAULT_ACTION).
 * Both-white cannot detect a lost line. */
#define ROBOT_LINE_LEFT_PIN 26
#define ROBOT_LINE_CENTRE_PIN 27
#define ROBOT_LINE_RIGHT_PIN 28
#define ROBOT_US_TRIG_PIN 6
#define ROBOT_US_ECHO_PIN 7
/* Onboard user button (Robo Pico and Maker Pi Pico): active LOW, to GND.
 * Pressed once to measure WHITE, then again to measure BLACK. */
#define ROBOT_CAL_BUTTON_PIN 20
/* Separate active-LOW user button to GND. Release then hold 1 second while
 * fault-stopped to perform a full watchdog reboot; startup may re-arm drive.
 * Not a run/stop switch, and not used by standalone encoder/motion tests. */
#define ROBOT_ACK_BUTTON_PIN 21
#define ROBOT_BUTTON_DEBOUNCE_MS 50u

/* Automatic fault recovery: after a permanent (motor/system) fault stop has
 * held, with motors off, for DELAY_MS, perform the same full watchdog reboot
 * as GP21. Startup checks/dwell then re-arm drive automatically, so the robot
 * WILL move again without anyone touching it. Sensor stops (line/range) are
 * excluded; they already recover on their own. At most MAX consecutive
 * automatic reboots; the count clears after CLEAR_MS of fault-free driving or
 * a power cycle. When exhausted, the robot stays stopped and GP21 still works.
 * Set ENABLE 0 to restore manual GP21-only acknowledgement. */
#ifndef ROBOT_AUTO_RECOVERY_ENABLE
#define ROBOT_AUTO_RECOVERY_ENABLE (!APP_IR_JUNCTION)
#endif
#define ROBOT_AUTO_RECOVERY_DELAY_MS 2000u
#define ROBOT_AUTO_RECOVERY_MAX 3u
#define ROBOT_AUTO_RECOVERY_CLEAR_MS 10000u

/* Normal junction stops use the stored ADC calibration without a button.
 * Only the explicit U-turn manoeuvre test calibrates on the track by default. */
#ifndef ROBOT_SKIP_IR_CALIBRATION
#define ROBOT_SKIP_IR_CALIBRATION (ROBOT_JUNCTION_STOP_ONLY || APP_IR_JUNCTION != 3)
#endif
#define ROBOT_IR_TEST_MIN_CONTRAST 200 /* minimum usable steering span for junction tests */
#define ROBOT_IR_WHITE_GP26 210u
#define ROBOT_IR_WHITE_GP27 210u
/* Same surface presets as the GP26 line-following sensor. */
#define ROBOT_IR_WHITE_GP28 ROBOT_IR_WHITE_GP26
#define ROBOT_IR_BLACK_GP26 3300u
#define ROBOT_IR_BLACK_GP27 4055u
#define ROBOT_IR_BLACK_GP28 ROBOT_IR_BLACK_GP26

#endif
