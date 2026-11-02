#ifndef S2_MOTOR_CONFIG_H
#define S2_MOTOR_CONFIG_H
#define LEFT_MOTOR_A 8
#define LEFT_MOTOR_B 9
#define RIGHT_MOTOR_A 10
#define RIGHT_MOTOR_B 11

// +1: A PWM/B LOW is vehicle-forward; -1 reverses that mapping.
// Right motor is mirror-mounted opposite left motor, so +1/+1 spun in place.
#define LEFT_FORWARD_POLARITY 1
#define RIGHT_FORWARD_POLARITY -1

/* Open-loop wheel balancing: scale PWM magnitude, never add to zero.
 * 1.10 gives the slower right wheel 10% more duty (16% -> 17.6%).
 * Applies to forward/reverse and steering; output is capped at MAX_DUTY_PERCENT. */
#define RIGHT_MOTOR_DUTY_GAIN 1.10f

#define PWM_WRAP 12499u
#define PWM_FREQUENCY_HZ 100.0f
#define MAX_DUTY_PERCENT 100.0f
/* The standalone timed demo was removed: in the integrated robot only
 * motor_task (robot_control_step) decides motion. See robot_config.h. */
#endif
