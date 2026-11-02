/* Motor prototype ported to the repository BSP and micro T-Kernel. */
/* libm defines the compiler's size_t; suppress the kernel's conflicting one. */
#define PROHIBIT_DEF_SIZE_T
#include <math.h>
#include "subsystem2.h"
#include "motor_config.h"
#include "../robot_config.h"
#include "../robot_state.h"

#if USE_PTMR
#error "Motor PWM slices require USE_PTMR=0 (physical timers share PWM)"
#endif

/* These fixed pairs must be channel A/B on slices 4/5. */
_Static_assert(LEFT_MOTOR_A == 8 && LEFT_MOTOR_B == 9 &&
               RIGHT_MOTOR_A == 10 && RIGHT_MOTOR_B == 11,
               "Motor pin changes require reviewing PWM slice ownership");

static ID motor_mutex;
static ID motor_owner;

bool motor_claim_owner(void) {
    if (motor_owner > 0) return motor_owner == tk_get_tid();
    motor_owner = tk_get_tid(); /* called only by the one motor task at startup */
    return true;
}
static bool owner_call(void) { return motor_owner > 0 && tk_get_tid() == motor_owner; }
static uint64_t time_us_64(void) {
    SYSTIM now;
    tk_get_otm(&now);
    return (((uint64_t)(uint32_t)now.hi << 32) | now.lo) * 1000u;
}
static UINT pwm_gpio_to_slice_num(UINT pin) { return (pin >> 1) & 7u; }
static void pwm_set_both_levels(UINT slice, uint16_t a, uint16_t b) {
    out_w(PWM_BASE + slice * 0x14u + PWM_CHx_CC, (UW)a | ((UW)b << 16));
}
static void motor_stop_locked(void);
static bool motor_init_locked(void);
static void motor_update_locked(void);
static bool motor_set_wheel_duty_locked(float left_percent, float right_percent);
static bool motor_forward_locked(float duty_percent);
static bool motor_reverse_locked(float duty_percent);
static bool motor_run_for_locked(float left_percent, float right_percent, uint32_t duration_ms);
static bool motor_turn_for_locked(motor_turn_direction_t direction,
                    float duty_percent, uint32_t duration_ms);
static bool motor_straight_for_locked(float duty_percent, uint32_t duration_ms);
static bool motor_left_for_locked(float duty_percent, uint32_t duration_ms);
static bool motor_right_for_locked(float duty_percent, uint32_t duration_ms);
static bool motor_u_turn_for_locked(float duty_percent, uint32_t duration_ms);
static motor_status_t motor_get_status_locked(void);
static motor_feedback_t motor_get_feedback_locked(void);
static bool initialized;
static motor_status_t motor_status = MOTOR_STOPPED;
static float commanded_left;
static float commanded_right;
static bool timed_command;
static uint64_t command_deadline_us;

static void write_motor(UINT pin_a, int polarity, float duty) {
    /* Multiplicative trim preserves stop and direction, including an inner
     * wheel deliberately commanded to zero while steering. Telemetry reports
     * nominal controller duty; this is the physical right-wheel correction. */
    float gain = pin_a == RIGHT_MOTOR_A ? RIGHT_MOTOR_DUTY_GAIN : 1.0f;
    float magnitude = fabsf(duty) * gain;
    if (magnitude > MAX_DUTY_PERCENT) magnitude = MAX_DUTY_PERCENT;
    float electrical_duty = (duty < 0.0f ? -magnitude : magnitude) * polarity;
    uint16_t level = (uint16_t)(fabsf(electrical_duty) *
                               (PWM_WRAP + 1.0f) / 100.0f);
    UINT slice = pwm_gpio_to_slice_num(pin_a);
    pwm_set_both_levels(slice,
                        electrical_duty >= 0.0f ? level : 0,
                        electrical_duty >= 0.0f ? 0 : level);
}

// Both inputs LOW; physical brake/coast behavior depends on the motor driver.
static void motor_stop_locked(void) {
    if (initialized) {
        pwm_set_both_levels(pwm_gpio_to_slice_num(LEFT_MOTOR_A), 0, 0);
        pwm_set_both_levels(pwm_gpio_to_slice_num(RIGHT_MOTOR_A), 0, 0);
    }
    commanded_left = commanded_right = 0.0f;
    timed_command = false;
    if (motor_status != MOTOR_FAULT) motor_status = MOTOR_STOPPED;
}

static bool reject_command(void) {
    motor_stop_locked();
    motor_status = MOTOR_FAULT; // Remains faulted until program restart.
    return false;
}

// Call once at startup; false indicates invalid PWM configuration.
static bool motor_init_locked(void) {
    if (initialized) return reject_command();
    const UINT pins[] = {LEFT_MOTOR_A, LEFT_MOTOR_B, RIGHT_MOTOR_A, RIGHT_MOTOR_B};
    float divider = (float)(SYSCLK * 1000000u) /
                    (PWM_FREQUENCY_HZ * (PWM_WRAP + 1.0f));
    for (UINT i = 0; i < 4; ++i) {
        gpio_set_val(pins[i], 0);
        gpio_set_pin(pins[i], GPIO_MODE_OUT);
    }
    if (!isfinite(RIGHT_MOTOR_DUTY_GAIN) || RIGHT_MOTOR_DUTY_GAIN <= 0.0f ||
        !isfinite(divider) || divider < 1.0f || divider >= 256.0f ||
        (LEFT_FORWARD_POLARITY != 1 && LEFT_FORWARD_POLARITY != -1) ||
        (RIGHT_FORWARD_POLARITY != 1 && RIGHT_FORWARD_POLARITY != -1) ||
        !isfinite(MAX_DUTY_PERCENT) || MAX_DUTY_PERCENT <= 0.0f ||
        MAX_DUTY_PERCENT > 100.0f) return reject_command();
    /* Release (never reset) the shared PWM block, without relying on the
     * optional buzzer to do it. Use atomic CLEAR to avoid SMP reset races. */
    out_w(RESETS_RESET + 0x3000u, RESETS_RESET_PWM);
    unsigned retries = 100000;
    while (!(in_w(RESETS_RESET_DONE) & RESETS_RESET_PWM)) {
        if (--retries == 0) return reject_command();
    }
    /* Own slices 4 and 5 only; never reset the shared PWM peripheral. */
    for (UINT i = 0; i < 4; i += 2) {
        UW base = PWM_BASE + (pins[i] / 2u) * 0x14u;
        out_w(base + PWM_CHx_CSR, 0);
        out_w(base + PWM_CHx_DIV, (UW)(divider * 16.0f));
        out_w(base + PWM_CHx_CTR, 0);
        out_w(base + PWM_CHx_TOP, PWM_WRAP);
        out_w(base + PWM_CHx_CC, 0);
    }
    for (UINT i = 0; i < 4; ++i) pwm_set_pin(pins[i]);
    pwm_set_enabled(LEFT_MOTOR_A, TRUE);
    pwm_set_enabled(RIGHT_MOTOR_A, TRUE);
    initialized = true;
    motor_stop_locked();
    return motor_status != MOTOR_FAULT;
}

// Must be called frequently; it ends timed commands without blocking callers.
// No background timer is installed: if this is not called, PWM keeps running.
static void motor_update_locked(void) {
    if (timed_command && time_us_64() >= command_deadline_us) {
        motor_stop_locked();
        if (motor_status != MOTOR_FAULT) motor_status = MOTOR_FINISHED;
    }
}

// Signed duty: positive forward, negative reverse, zero stop.
// Replaces the current command and cancels its timer.
// Stop and allow physical settling before changing either wheel's direction.
static bool motor_set_wheel_duty_locked(float left_percent, float right_percent) {
    motor_update_locked();
    if (motor_status == MOTOR_FAULT) return false;
#if !ROBOT_DRIVE_ENABLE || APP_TEST
    if (left_percent != 0.0f || right_percent != 0.0f) return reject_command();
#endif
    if (!initialized || !isfinite(left_percent) || !isfinite(right_percent) ||
        fabsf(left_percent) > MAX_DUTY_PERCENT ||
        fabsf(right_percent) > MAX_DUTY_PERCENT) return reject_command();
    // Reject direct reversals while the old command is still active.
    if (left_percent * commanded_left < 0.0f ||
        right_percent * commanded_right < 0.0f) return reject_command();

    timed_command = false;
    commanded_left = left_percent;
    commanded_right = right_percent;
    write_motor(LEFT_MOTOR_A, LEFT_FORWARD_POLARITY, left_percent);
    write_motor(RIGHT_MOTOR_A, RIGHT_FORWARD_POLARITY, right_percent);
    motor_status = (left_percent == 0.0f && right_percent == 0.0f)
                   ? MOTOR_STOPPED : MOTOR_MOVING;
    return true;
}

static bool motor_forward_locked(float duty_percent) {
    if (duty_percent < 0.0f) return reject_command();
    return motor_set_wheel_duty_locked(duty_percent, duty_percent);
}

static bool motor_reverse_locked(float duty_percent) {
    if (duty_percent < 0.0f) return reject_command();
    return motor_set_wheel_duty_locked(-duty_percent, -duty_percent);
}

// Start a timed command and return immediately. true = accepted, not completed.
static bool motor_run_for_locked(float left_percent, float right_percent, uint32_t duration_ms) {
    if (duration_ms == 0) {
        motor_stop_locked();
        if (!initialized || motor_status == MOTOR_FAULT) return false;
        motor_status = MOTOR_FINISHED;
        return true;
    }
    if (!motor_set_wheel_duty_locked(left_percent, right_percent)) return false;
    command_deadline_us = time_us_64() + (uint64_t)duration_ms * 1000u;
    timed_command = true;
    return true;
}

// Time-based pivot, NOT a request for an angle.
static bool motor_turn_for_locked(motor_turn_direction_t direction,
                    float duty_percent, uint32_t duration_ms) {
    if (!isfinite(duty_percent) || duty_percent < 0.0f ||
        duty_percent > MAX_DUTY_PERCENT) return reject_command();
    if (direction == MOTOR_TURN_LEFT)
        return motor_run_for_locked(-duty_percent, duty_percent, duration_ms);
    if (direction == MOTOR_TURN_RIGHT)
        return motor_run_for_locked(duty_percent, -duty_percent, duration_ms);
    return reject_command();
}

// Convenience commands: return immediately; keep calling motor_update_locked().
// Positive duty only. Stop and settle before changing wheel directions.
static bool motor_straight_for_locked(float duty_percent, uint32_t duration_ms) {
    if (!isfinite(duty_percent) || duty_percent < 0.0f ||
        duty_percent > MAX_DUTY_PERCENT) return reject_command();
    return motor_run_for_locked(duty_percent, duty_percent, duration_ms);
}

static bool motor_left_for_locked(float duty_percent, uint32_t duration_ms) {
    return motor_turn_for_locked(MOTOR_TURN_LEFT, duty_percent, duration_ms);
}

static bool motor_right_for_locked(float duty_percent, uint32_t duration_ms) {
    return motor_turn_for_locked(MOTOR_TURN_RIGHT, duty_percent, duration_ms);
}

// Leftward pivot intended as a U-turn after duration has been calibrated.
// This does not measure or guarantee 180 degrees.
static bool motor_u_turn_for_locked(float duty_percent, uint32_t duration_ms) {
    return motor_turn_for_locked(MOTOR_TURN_LEFT, duty_percent, duration_ms);
}

static motor_status_t motor_get_status_locked(void) { return motor_status; }

static motor_feedback_t motor_get_feedback_locked(void) {
    uint64_t now = time_us_64();
    motor_feedback_t result = {
        .status = motor_status,
        .commanded_left_duty_percent = commanded_left,
        .commanded_right_duty_percent = commanded_right,
        .timed_command = timed_command,
        .remaining_ms = 0,
        .timestamp_us = now,
        .measured_motion_available = false
    };
    if (timed_command && now < command_deadline_us) {
        result.remaining_ms = (uint32_t)((command_deadline_us - now + 999u) / 1000u);
    }
    return result;
}


/* Public entry points: one lock protects PWM and all software state. */
void motor_stop(void) {
    if (!owner_call()) { robot_request_stop(ROBOT_FAULT_MOTOR); return; }
    /* Safety output never waits for a feedback reader holding the mutex. */
    if (initialized) {
        pwm_set_both_levels(pwm_gpio_to_slice_num(LEFT_MOTOR_A), 0, 0);
        pwm_set_both_levels(pwm_gpio_to_slice_num(RIGHT_MOTOR_A), 0, 0);
    }
    if (motor_mutex <= 0 || tk_loc_mtx(motor_mutex, TMO_POL) < E_OK) { return; }
    motor_stop_locked();
    tk_unl_mtx(motor_mutex);
}

bool motor_init(void) {
    if (motor_owner > 0) return false;
    /* Startup-only API, called before subsystem tasks are started. */
    if (motor_mutex <= 0) {
        T_CMTX config = {0};
        config.mtxatr = TA_INHERIT;
        motor_mutex = tk_cre_mtx(&config);
        if (motor_mutex < E_OK) return false;
    }
    if (motor_mutex <= 0 || tk_loc_mtx(motor_mutex, TMO_FEVR) < E_OK) { return false; }
    bool result = motor_init_locked();
    tk_unl_mtx(motor_mutex);
    return result;
}

void motor_update(void) {
    if (!owner_call()) return;
    if (motor_mutex <= 0 || tk_loc_mtx(motor_mutex, TMO_POL) < E_OK) { return; }
    motor_update_locked();
    tk_unl_mtx(motor_mutex);
}

bool motor_set_wheel_duty(float left_percent, float right_percent) {
    if (!owner_call()) return false;
    if (motor_mutex <= 0 || tk_loc_mtx(motor_mutex, TMO_FEVR) < E_OK) { return false; }
    bool result = motor_set_wheel_duty_locked(left_percent, right_percent);
    tk_unl_mtx(motor_mutex);
    return result;
}

bool motor_forward(float duty_percent) {
    if (!owner_call()) return false;
    if (motor_mutex <= 0 || tk_loc_mtx(motor_mutex, TMO_FEVR) < E_OK) { return false; }
    bool result = motor_forward_locked(duty_percent);
    tk_unl_mtx(motor_mutex);
    return result;
}

bool motor_reverse(float duty_percent) {
    if (!owner_call()) return false;
    if (motor_mutex <= 0 || tk_loc_mtx(motor_mutex, TMO_FEVR) < E_OK) { return false; }
    bool result = motor_reverse_locked(duty_percent);
    tk_unl_mtx(motor_mutex);
    return result;
}

bool motor_run_for(float left_percent, float right_percent, uint32_t duration_ms) {
    if (!owner_call()) return false;
    if (motor_mutex <= 0 || tk_loc_mtx(motor_mutex, TMO_FEVR) < E_OK) { return false; }
    bool result = motor_run_for_locked(left_percent, right_percent, duration_ms);
    tk_unl_mtx(motor_mutex);
    return result;
}

bool motor_turn_for(motor_turn_direction_t direction,
                    float duty_percent, uint32_t duration_ms) {
    if (!owner_call()) return false;
    if (motor_mutex <= 0 || tk_loc_mtx(motor_mutex, TMO_FEVR) < E_OK) { return false; }
    bool result = motor_turn_for_locked(direction, duty_percent, duration_ms);
    tk_unl_mtx(motor_mutex);
    return result;
}

bool motor_straight_for(float duty_percent, uint32_t duration_ms) {
    if (!owner_call()) return false;
    if (motor_mutex <= 0 || tk_loc_mtx(motor_mutex, TMO_FEVR) < E_OK) { return false; }
    bool result = motor_straight_for_locked(duty_percent, duration_ms);
    tk_unl_mtx(motor_mutex);
    return result;
}

bool motor_left_for(float duty_percent, uint32_t duration_ms) {
    if (!owner_call()) return false;
    if (motor_mutex <= 0 || tk_loc_mtx(motor_mutex, TMO_FEVR) < E_OK) { return false; }
    bool result = motor_left_for_locked(duty_percent, duration_ms);
    tk_unl_mtx(motor_mutex);
    return result;
}

bool motor_right_for(float duty_percent, uint32_t duration_ms) {
    if (!owner_call()) return false;
    if (motor_mutex <= 0 || tk_loc_mtx(motor_mutex, TMO_FEVR) < E_OK) { return false; }
    bool result = motor_right_for_locked(duty_percent, duration_ms);
    tk_unl_mtx(motor_mutex);
    return result;
}

bool motor_u_turn_for(float duty_percent, uint32_t duration_ms) {
    if (!owner_call()) return false;
    if (motor_mutex <= 0 || tk_loc_mtx(motor_mutex, TMO_FEVR) < E_OK) { return false; }
    bool result = motor_u_turn_for_locked(duty_percent, duration_ms);
    tk_unl_mtx(motor_mutex);
    return result;
}

motor_status_t motor_get_status(void) {
    if (motor_mutex <= 0 || tk_loc_mtx(motor_mutex, TMO_FEVR) < E_OK) { return MOTOR_FAULT; }
    motor_status_t result = motor_get_status_locked();
    tk_unl_mtx(motor_mutex);
    return result;
}

motor_feedback_t motor_get_feedback(void) {
    if (motor_mutex <= 0 || tk_loc_mtx(motor_mutex, TMO_FEVR) < E_OK) { return (motor_feedback_t){.status = MOTOR_FAULT}; }
    motor_feedback_t result = motor_get_feedback_locked();
    tk_unl_mtx(motor_mutex);
    return result;
}

