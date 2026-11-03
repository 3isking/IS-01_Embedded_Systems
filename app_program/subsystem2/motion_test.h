#ifndef MOTION_TEST_H
#define MOTION_TEST_H
#include "../robot_model.h"
#include "motor_config.h"

enum { MT_WAIT, MT_FORWARD, MT_SETTLE, MT_TURN_LEFT, MT_FINAL_SETTLE, MT_DONE, MT_ABORT };
enum { MT_OK, MT_DISABLED, MT_FEEDBACK, MT_RANGE, MT_STOP_REQUEST,
       MT_TIMEOUT, MT_STALL, MT_WRONG_DIRECTION };
#define MT_DUTY MOTOR_TEST_DUTY
#define MT_TIMEOUT_MS MOTOR_TEST_TIMEOUT_MS
#define MT_STALL_MS MOTOR_ENCODER_STALL_MS
#define MT_SETTLE_MS MOTOR_TEST_SETTLE_MS

typedef struct {
    uint8_t phase, reason;
    bool button_initialised, raw_button, stable_button, released;
    uint32_t button_since, phase_since, last_progress_ms[2];
    int32_t origin[2], last_progress[2], progress[2];
} MotionTest;

uint32_t motion_forward_target(unsigned wheel);
uint32_t motion_turn_target(unsigned wheel);
RobotDecision motion_test_step(MotionTest *test, uint32_t now,
                              int32_t left, int32_t right, bool encoder_valid,
                              bool range_clear, bool stop_requested,
                              bool button_pressed, bool enabled);
#endif
