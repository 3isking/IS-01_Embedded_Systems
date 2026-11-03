#ifndef ENCODER_MOTOR_CONTROL_H
#define ENCODER_MOTOR_CONTROL_H
#include "../robot_model.h"

enum { EM_OK, EM_INVALID, EM_STALL, EM_WRONG_DIRECTION };
typedef struct {
    int8_t previous[2], direction[2];
    int32_t progress_count[2], window_count[2], correction_milli;
    uint32_t progress_ms[2], window_ms;
    uint8_t fault;
    bool window_active;
} EncoderMotorControl;

/* Reset whenever the actual motor command is stopped by a safety interlock.
 * Apply before the driver, on every control tick. Caller latches any fault.
 * Stop requests remain zero: this controller never starts motion on its own. */
void encoder_motor_reset(EncoderMotorControl *control);
RobotDecision encoder_motor_apply(EncoderMotorControl *control,
                                  RobotDecision requested, uint32_t now,
                                  int32_t left, int32_t right, bool valid);
#endif
