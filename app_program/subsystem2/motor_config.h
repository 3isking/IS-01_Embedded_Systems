#ifndef S2_MOTOR_CONFIG_H
#define S2_MOTOR_CONFIG_H
#define LEFT_MOTOR_A 8
#define LEFT_MOTOR_B 9
#define RIGHT_MOTOR_A 10
#define RIGHT_MOTOR_B 11

// +1: A PWM/B LOW is vehicle-forward; -1 reverses that mapping.
// Verify separately for each motor after mounting.
#define LEFT_FORWARD_POLARITY 1
#define RIGHT_FORWARD_POLARITY 1

#define PWM_WRAP 12499u
#define PWM_FREQUENCY_HZ 100.0f
#define MAX_DUTY_PERCENT 100.0f
#define ENABLE_DEMO 0 // Set to 1 for the automatic movement demo.

// Starting guesses only. Calibrate on the floor at DEMO_DUTY_PERCENT.
// Lifted-wheel testing checks directions, not actual turning angles.
#define DEMO_DUTY_PERCENT 40.0f
#define DEMO_STRAIGHT_MS 1000u
#define DEMO_LEFT_MS 500u
#define DEMO_RIGHT_MS 500u
#define DEMO_U_TURN_MS 1000u
#define DEMO_SETTLE_MS 2000u

#endif
