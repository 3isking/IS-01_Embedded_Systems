#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* Integration defaults. Review docs/ROBOT_INTEGRATION.md BEFORE enabling drive.
 * TEST=1 always inhibits motor output, regardless of this setting.
 * Enabling drive arms automatically after calibration + healthy startup dwell;
 * a local power/reset starts a new run. There is no remote navigation input. */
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
#ifndef ROBOT_MOVEMENT_SERIAL_ONLY
#define ROBOT_MOVEMENT_SERIAL_ONLY 1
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
/* GP28 ONLY: normalised 0=white, 1000=black. A smaller hysteresis band
 * detects weaker black bars and returns to white sooner in narrow gaps.
 * GP26/GP27 steering thresholds and all Code 39 checks stay unchanged. */
#define ROBOT_BARCODE_BLACK_LEVEL 550 /* was 600: enter black more readily */
#define ROBOT_BARCODE_WHITE_LEVEL 500 /* was 400: leave black more readily */
#define ROBOT_LINE_MAX_AGE_MS 60u
#define ROBOT_RANGE_MAX_AGE_MS 350u /* >= S5_FAULT_MS (300 ms) + loop margin */
#define ROBOT_LINE_LOSS_MS 300u
#define ROBOT_CONTROL_MAX_GAP_MS 30u
/* Low-speed test profile. PWM percent is NOT a measured speed.
 * Recheck obstacle stopping distance on hardware after increasing duty. */
#define ROBOT_BASE_DUTY 16 /* percent; modest increase from 12 for straight testing */
#define ROBOT_STEER_DUTY 12 /* proportional trim; reduced from 16 (<60% black) */
#define ROBOT_SHARP_OUTER_DUTY 24 /* outer wheel on steep bend; reduced from 30 */
#define ROBOT_SHARP_BOOST_MAX 2 /* sustained bend peaks at 26%, previously 33% */
/* Slower drive profile, retaining the latest local drive-test tuning. */
#define ROBOT_STEER_MIN_DUTY 12 /* minimum trim must not exceed ROBOT_STEER_DUTY */
#define ROBOT_SHARP_ERROR 300 /* engage tight pivot at 30% differential, not 60% */
#define ROBOT_JUNCTION_OBSERVE_MS 150u /* straight observation before committing to an edge turn */
#define ROBOT_CROSSING_MAX_MS 250u /* straight over both-black; stop if it persists */
#define ROBOT_CROSSING_EXIT_MS 40u /* ignore brief side-branch edge after both-black */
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

/* Report section 2: Robo Pico wiring authority (NOT Maker Pi Pico bench wiring).
 * GP28 battery-sense link MUST be disconnected before connecting barcode IR.
 * Echo MUST be level-shifted to <=3.3 V. Servo/encoders are reserved, not driven. */
/* Legacy pin names: GP28 is barcode-only. GP26 is LEFT of the steering
 * line, GP27 is RIGHT. Both white -> forward; either black -> turn toward
 * that sensor; both black -> bounded straight crossing, then stop.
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
#define ROBOT_AUTO_RECOVERY_ENABLE 1
#endif
#define ROBOT_AUTO_RECOVERY_DELAY_MS 2000u
#define ROBOT_AUTO_RECOVERY_MAX 3u
#define ROBOT_AUTO_RECOVERY_CLEAR_MS 10000u

/* Set 1 to use log-derived WHITE/BLACK ADC counts immediately on boot;
 * set 0 to require interactive GP20 WHITE/BLACK button calibration. */
#define ROBOT_SKIP_IR_CALIBRATION 1
#define ROBOT_IR_WHITE_GP26 210u
#define ROBOT_IR_WHITE_GP27 210u
/* Same surface presets as the GP26 line-following sensor. */
#define ROBOT_IR_WHITE_GP28 ROBOT_IR_WHITE_GP26
#define ROBOT_IR_BLACK_GP26 3300u
#define ROBOT_IR_BLACK_GP27 4055u
#define ROBOT_IR_BLACK_GP28 ROBOT_IR_BLACK_GP26

#endif
