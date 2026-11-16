#ifndef S2_MOTOR_CONFIG_H
#define S2_MOTOR_CONFIG_H
#define LEFT_MOTOR_A 8
#define LEFT_MOTOR_B 9
#define RIGHT_MOTOR_A 10
#define RIGHT_MOTOR_B 11

/* Measured chassis geometry for encoder odometry / differential-drive turns.
 * Track width is the distance between wheel centre lines, not outer edges.
 * Encoder calibration: 10 wheel revolutions measured 29000 x4 counts on
 * each wheel, with no invalid transitions. Signs below normalise forward. */
#define LEFT_ENCODER_A 4u
#define LEFT_ENCODER_B 5u
#define RIGHT_ENCODER_A 16u
#define RIGHT_ENCODER_B 17u
#define MOTOR_WHEEL_DIAMETER_MM 63u
#define MOTOR_TRACK_WIDTH_MM 100u
#define LEFT_ENCODER_COUNTS_PER_REV 2900u
#define RIGHT_ENCODER_COUNTS_PER_REV 2900u
/* Powered wheels-lifted check: both physical forward rotations previously
 * produced negative normalised counts. Inverted signs restore forward > 0. */
#define LEFT_ENCODER_FORWARD_SIGN (-1)
#define RIGHT_ENCODER_FORWARD_SIGN 1

/* Encoder glitch tolerance (leaky bucket, per wheel, evaluated in the ISR).
 * An ambiguous capture (both edges on one pin, or a two-bit jump) is usually
 * a sub-microsecond noise spike, not lost travel; each costs at most ~2 x4
 * counts (~0.1 mm) and the decoder resyncs on the next edge of that pin.
 * Up to LIMIT such glitches are tolerated; one is forgiven per DECAY_COUNTS
 * valid transitions. Exceeding the budget latches invalid (fault stop) as
 * before. LIMIT 0 restores the strict "first glitch faults" behaviour.
 * This hides occasional noise; it does NOT fix a bad wire or missing pull-up. */
#ifndef ENCODER_GLITCH_LIMIT
#define ENCODER_GLITCH_LIMIT 20u /* was 3: the right encoder still latched in normal driving */
#endif
#ifndef ENCODER_GLITCH_DECAY_COUNTS
#define ENCODER_GLITCH_DECAY_COUNTS 145u /* 1/20 wheel rev (~3 mm); was 290 */
#endif
/* Worst case with these values: a 20-glitch burst is ~40 counts (~2.7 mm) of
 * odometry error; sustained, 1 glitch per 145 counts is under 1.5%. */

/* Encoder motor feedback tuning. Geometry/counts above are the calibration
 * authority; leave these enabled for normal driving. Trim is PWM percentage
 * points, NOT a measured speed setting. */
#define MOTOR_ENCODER_SYNC_ENABLE 1
#define MOTOR_ENCODER_SYNC_WINDOW_MS 100u
#define MOTOR_ENCODER_SYNC_MAX_TRIM 4 /* extra duty on the slower wheel */
#define MOTOR_ENCODER_SYNC_GAIN_NUM 1 /* PWM points per mm of window error */
#define MOTOR_ENCODER_SYNC_GAIN_DEN 2
/* Fault-stop sensitivity. Loosened from 1000 ms / 8 counts, which faulted
 * too often in normal driving. A genuinely jammed wheel is now powered for
 * up to STALL_MS before the stop; keep duties modest. 58 counts = 2% of a
 * wheel revolution (~4 mm of backward travel), was 8 (~0.5 mm). */
#define MOTOR_ENCODER_STALL_MS 2500u
#define MOTOR_ENCODER_PROGRESS_COUNTS 2
#define MOTOR_ENCODER_WRONG_DIRECTION_COUNTS 58

/* Powered validation / future distance-and-angle manoeuvre tuning.
 * 1000 = nominal geometry. Adjust distance or turn scale independently after
 * floor measurements, without changing decoder resolution or pin mapping. */
#define MOTOR_DISTANCE_SCALE_PERMILLE 1000u
#define MOTOR_TURN_SCALE_PERMILLE 1000u
#define MOTOR_TEST_FORWARD_MM 100u
#define MOTOR_TEST_TURN_MDEG 90000u
#define MOTOR_TEST_DUTY 16
#define MOTOR_TEST_TIMEOUT_MS 8000u
#define MOTOR_TEST_SETTLE_MS 1000u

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
