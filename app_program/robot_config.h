#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* Integration defaults. Review docs/ROBOT_INTEGRATION.md BEFORE enabling drive.
 * TEST=1 always inhibits motor output, regardless of this setting.
 * Enabling drive arms automatically after calibration + healthy startup dwell;
 * a local power/reset starts a new run. There is no remote navigation input. */
#define ROBOT_DRIVE_ENABLE 1
/* TEMPORARY TEST BYPASS: 0 logs range but disables ALL ultrasonic motion
 * inhibits (startup, obstacle, stale data and faults). Restore 1 to protect
 * against obstacles. Other sensor/motor/system protections stay enabled. */
#ifndef ROBOT_ULTRASONIC_STOP_ENABLE
#define ROBOT_ULTRASONIC_STOP_ENABLE 0
#endif
#define ROBOT_START_DWELL_MS 500u
#define ROBOT_SENSOR_RECOVERY_MS 1000u /* continuous healthy line + clear range */
#define ROBOT_SENSOR_RECOVERY_SAMPLES 3u /* distinct range updates, not loop ticks */
#define ROBOT_MOTOR_PERIOD_MS 5u
#define ROBOT_LINE_PERIOD_MS 5u /* 200 Hz steering; measure target loop jitter */
#define ROBOT_LINE_MAX_AGE_MS 60u
#define ROBOT_RANGE_MAX_AGE_MS 350u /* >= S5_FAULT_MS (300 ms) + loop margin */
#define ROBOT_BARCODE_DEBUG 1 /* buffered bar-width diagnostics; 0 disables */
#define ROBOT_LINE_LOSS_MS 300u
#define ROBOT_CONTROL_MAX_GAP_MS 30u
/* Slower drive profile, retaining the latest local drive-test tuning. */
#define ROBOT_BASE_DUTY 18 /* percent, NOT measured cm/s; straight cruise duty */
#define ROBOT_STEER_DUTY 32 /* proportional edge correction (<60% black) */
#define ROBOT_STEER_MIN_DUTY 18 /* weakest edge: 36% outer / 0% inner */
#define ROBOT_SHARP_ERROR 300 /* engage tight pivot at 30% differential, not 60% */
#define ROBOT_JUNCTION_OBSERVE_MS 150u /* straight observation before committing to an edge turn */
#define ROBOT_CROSSING_MAX_MS 250u /* straight over both-black; stop if it persists */
#define ROBOT_CROSSING_EXIT_MS 40u /* ignore brief side-branch edge after both-black */
#define ROBOT_SHARP_OUTER_DUTY 52 /* slightly faster tight turn; 52–57% outer duty */
#define ROBOT_SHARP_BOOST_MAX 5 /* extra outer % ramped over sustained bend */
#define ROBOT_SHARP_INNER_DUTY 0 /* inner wheel 0% on steep bend for tight pivot */
#define ROBOT_STEER_DIRECTION (-1) /* -1 reverses turn side to match M1/M2 & IR wiring */
/* TEMPORARY bench override: accept any nonzero calibration contrast.
 * Noisy/weak sensors can steer incorrectly. Restore 200 after debugging.
 * Keep at least 1 to prevent division by zero in robot_line_classify(). */
#define ROBOT_MIN_IR_CONTRAST 1
/* No tested hump limit yet. Zero disables this optional measurement-based stop.
 * Hump height remains invalid until real encoder odometry is implemented. */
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
#define ROBOT_BUTTON_DEBOUNCE_MS 50u

/* Set 1 to use log-derived WHITE/BLACK ADC counts immediately on boot;
 * set 0 to require interactive GP20 WHITE/BLACK button calibration. */
#define ROBOT_SKIP_IR_CALIBRATION 1
#define ROBOT_IR_WHITE_GP26 210u
#define ROBOT_IR_WHITE_GP27 210u
#define ROBOT_IR_WHITE_GP28 205u
#define ROBOT_IR_BLACK_GP26 3300u
#define ROBOT_IR_BLACK_GP27 4055u
#define ROBOT_IR_BLACK_GP28 3250u

#endif
