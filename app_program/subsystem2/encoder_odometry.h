#ifndef ENCODER_ODOMETRY_H
#define ENCODER_ODOMETRY_H
#include <stdint.h>
#include "motor_config.h"

/* Reusable geometry-to-target conversion. Positive distance means forward;
 * positive angle means a counterclockwise in-place pivot (left reverse,
 * right forward). Calibration scales are applied to motion targets only. */
static inline int32_t encoder_distance_target_counts(int32_t mm, uint32_t cpr)
{
    int64_t numerator = (int64_t)mm * cpr * MOTOR_DISTANCE_SCALE_PERMILLE * 1000;
    int64_t denominator = (int64_t)MOTOR_WHEEL_DIAMETER_MM * 3141593;
    return (int32_t)((numerator + (mm < 0 ? -denominator / 2 : denominator / 2)) / denominator);
}
static inline int32_t encoder_turn_target_counts(int32_t angle_mdeg, uint32_t cpr)
{
    int64_t numerator = (int64_t)angle_mdeg * MOTOR_TRACK_WIDTH_MM * cpr * MOTOR_TURN_SCALE_PERMILLE;
    int64_t denominator = (int64_t)360000 * MOTOR_WHEEL_DIAMETER_MM * 1000;
    return (int32_t)((numerator + (angle_mdeg < 0 ? -denominator / 2 : denominator / 2)) / denominator);
}

/* Integer pi approximation. Use 64-bit intermediates, never PWM as distance. */
static inline int64_t encoder_travel_um(int32_t counts, uint32_t counts_per_rev)
{
    return (int64_t)counts * MOTOR_WHEEL_DIAMETER_MM * 3141593 /
           ((int64_t)counts_per_rev * 1000);
}
static inline int32_t encoder_centre_mm(int32_t left, int32_t right)
{
    return (int32_t)((encoder_travel_um(left, LEFT_ENCODER_COUNTS_PER_REV) +
                      encoder_travel_um(right, RIGHT_ENCODER_COUNTS_PER_REV)) / 2000);
}
static inline int32_t encoder_heading_mdeg(int32_t left, int32_t right)
{
    /* Positive = counterclockwise/left turn; heading is cumulative, not wrapped. */
    int64_t difference = encoder_travel_um(right, RIGHT_ENCODER_COUNTS_PER_REV) -
                         encoder_travel_um(left, LEFT_ENCODER_COUNTS_PER_REV);
    return (int32_t)(difference * 180000 * 1000 /
                      ((int64_t)MOTOR_TRACK_WIDTH_MM * 3141593));
}
#endif
