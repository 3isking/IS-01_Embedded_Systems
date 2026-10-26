#ifndef S2_DRV_MOTOR_H
#define S2_DRV_MOTOR_H
#include <stdbool.h>
#include <stdint.h>
/* Task context only. Only motor_task may issue movement commands.
 * Other tasks publish sensor data or call robot_request_stop(); they must not
 * compete for PWM ownership. motor_stop() from another task latches a stop.
 * subsystem2_init initializes once; motor_task services command deadlines.
 * Duty is percent, duration is ms; feedback is commanded, never measured.
 * Stop and allow physical settling before reversing a wheel.
 */
typedef enum {
    MOTOR_STOPPED,
    MOTOR_MOVING,
    MOTOR_FINISHED,
    MOTOR_FAULT
} motor_status_t;

typedef enum { MOTOR_TURN_LEFT, MOTOR_TURN_RIGHT } motor_turn_direction_t;

typedef struct {
    motor_status_t status;
    float commanded_left_duty_percent;  // Signed; NOT measured wheel speed.
    float commanded_right_duty_percent;
    bool timed_command;
    uint32_t remaining_ms;
    uint64_t timestamp_us;
    bool measured_motion_available;     // Always false in this implementation.
} motor_feedback_t;

void motor_stop(void);
bool motor_init(void);
bool motor_claim_owner(void); /* motor_task startup ONLY */
void motor_update(void);
bool motor_set_wheel_duty(float left_percent, float right_percent);
bool motor_forward(float duty_percent);
bool motor_reverse(float duty_percent);
bool motor_run_for(float left_percent, float right_percent, uint32_t duration_ms);
bool motor_turn_for(motor_turn_direction_t direction,
                    float duty_percent, uint32_t duration_ms);
bool motor_straight_for(float duty_percent, uint32_t duration_ms);
bool motor_left_for(float duty_percent, uint32_t duration_ms);
bool motor_right_for(float duty_percent, uint32_t duration_ms);
bool motor_u_turn_for(float duty_percent, uint32_t duration_ms);
motor_status_t motor_get_status(void);
motor_feedback_t motor_get_feedback(void);
#endif
