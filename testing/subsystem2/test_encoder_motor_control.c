#include <assert.h>
#include <stdio.h>
#include "../../app_program/subsystem2/encoder_motor_control.h"
#include "../../app_program/subsystem2/encoder_odometry.h"

static RobotDecision request(int left, int right)
{
    return (RobotDecision){left, right, ROBOT_FOLLOWING, 0};
}
int main(void)
{
    EncoderMotorControl c = {0};
    RobotDecision d = encoder_motor_apply(&c, request(16, 16), 0, 0, 0, true);
    assert(d.left_duty == 16 && d.right_duty == 16);
    d = encoder_motor_apply(&c, request(16, 16), 100, 150, 100, true);
    assert(d.left_duty == 16 && d.right_duty > 16);
    for (unsigned i = 2; i < 20; ++i) {
        d = encoder_motor_apply(&c, request(16, 16), i * 100, i * 150, i * 100, true);
        assert(d.right_duty <= 16 + MOTOR_ENCODER_SYNC_MAX_TRIM);
        assert(d.left_duty == 16);
    }
    /* Any safety stop stays zero and discards trim history. */
    d = encoder_motor_apply(&c, request(0, 0), 2000, 3000, 2000, false);
    assert(!d.left_duty && !d.right_duty && !c.fault);
    d = encoder_motor_apply(&c, request(16, 16), 2010, 3000, 2000, true);
    assert(d.left_duty == 16 && d.right_duty == 16);
    encoder_motor_reset(&c);
    encoder_motor_apply(&c, request(12, 24), 0, 0, 0, true);
    d = encoder_motor_apply(&c, request(12, 24), 100, 100, 200, true);
    assert(d.left_duty == 12 && d.right_duty == 24); /* intended steering ratio */
    encoder_motor_reset(&c);
    encoder_motor_apply(&c, request(-16, 16), 0, 0, 0, true);
    d = encoder_motor_apply(&c, request(-16, 16), 100, -150, 100, true);
    assert(d.left_duty == -16 && d.right_duty > 16); /* pivot direction preserved */
    d = encoder_motor_apply(&c, request(0, 16), 110, -150, 110, true);
    assert(d.left_duty == 0 && d.right_duty == 16);
    encoder_motor_reset(&c);
    encoder_motor_apply(&c, request(16, 16), 0, 0, 0, true);
    d = encoder_motor_apply(&c, request(16, 16), MOTOR_ENCODER_STALL_MS, 0, 50, true);
    assert(!d.left_duty && !d.right_duty && c.fault == EM_STALL);
    encoder_motor_reset(&c);
    encoder_motor_apply(&c, request(16, 16), 0, 0, 0, true);
    d = encoder_motor_apply(&c, request(16, 16), 10,
                            -MOTOR_ENCODER_WRONG_DIRECTION_COUNTS, 5, true);
    assert(d.left_duty && c.fault == EM_OK); /* at the threshold: still driving */
    d = encoder_motor_apply(&c, request(16, 16), 20,
                            -MOTOR_ENCODER_WRONG_DIRECTION_COUNTS - 1, 10, true);
    assert(!d.left_duty && !d.right_duty && c.fault == EM_WRONG_DIRECTION);
    encoder_motor_reset(&c);
    encoder_motor_apply(&c, request(16, 16), 0, 0, 0, true);
    d = encoder_motor_apply(&c, request(16, 16), MOTOR_ENCODER_STALL_MS - 10, 0, 50, true);
    assert(d.left_duty && c.fault == EM_OK); /* just under the stall time */
    encoder_motor_reset(&c);
    d = encoder_motor_apply(&c, request(16, 16), 0, 0, 0, false);
    assert(!d.left_duty && !d.right_duty && c.fault == EM_INVALID);
    /* Geometry conversion is reusable, signed and zero preserving. */
    assert(encoder_distance_target_counts(100, 2900) == 1465);
    assert(encoder_distance_target_counts(-100, 2900) == -1465);
    assert(encoder_distance_target_counts(0, 2900) == 0);
    assert(encoder_turn_target_counts(90000, 2900) == 1151);
    assert(encoder_turn_target_counts(-90000, 2900) == -1151);
    assert(encoder_turn_target_counts(180000, 2900) == 2302);
    puts("Encoder motor control passed (trim, steering ratios, pivots, stops, stall, direction, target conversion).");
    return 0;
}
