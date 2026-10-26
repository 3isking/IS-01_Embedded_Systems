#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* Integration defaults. Review docs/ROBOT_INTEGRATION.md BEFORE enabling drive.
 * TEST=1 always inhibits motor output, regardless of this setting.
 * Enabling drive arms automatically after calibration + healthy startup dwell;
 * a local power/reset starts a new run. There is no remote navigation input. */
#define ROBOT_DRIVE_ENABLE 0
#define ROBOT_START_DWELL_MS 2000u
#define ROBOT_MOTOR_PERIOD_MS 10u
#define ROBOT_LINE_PERIOD_MS 10u /* bring-up rate, NOT the unproven 1 ms barcode target */
#define ROBOT_LINE_MAX_AGE_MS 60u
#define ROBOT_RANGE_MAX_AGE_MS 250u
#define ROBOT_LINE_LOSS_MS 300u
#define ROBOT_CONTROL_MAX_GAP_MS 30u
#define ROBOT_BASE_DUTY 25 /* percent, NOT measured cm/s; calibrate on lifted wheels */
#define ROBOT_STEER_DUTY 15
#define ROBOT_MIN_IR_CONTRAST 200
/* No tested hump limit yet. Zero disables this optional measurement-based stop.
 * Hump height remains invalid until real encoder odometry is implemented. */
#define ROBOT_MAX_HUMP_MM 0

/* Report section 2: Robo Pico wiring authority (NOT Maker Pi Pico bench wiring).
 * GP28 battery-sense link MUST be disconnected before connecting right IR.
 * Echo MUST be level-shifted to <=3.3 V. Servo/encoders are reserved, not driven. */
#define ROBOT_LINE_LEFT_PIN 26
#define ROBOT_LINE_CENTRE_PIN 27
#define ROBOT_LINE_RIGHT_PIN 28
#define ROBOT_US_TRIG_PIN 6
#define ROBOT_US_ECHO_PIN 7
/* Onboard user button (Robo Pico and Maker Pi Pico): active LOW, to GND.
 * Pressed once to measure WHITE, then again to measure BLACK. */
#define ROBOT_CAL_BUTTON_PIN 20
#define ROBOT_BUTTON_DEBOUNCE_MS 50u

#endif
