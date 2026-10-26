#include "subsystem2.h"
#include "motor_config.h"

#if ENABLE_DEMO && !APP_TEST
// Demonstration only: service timed commands while waiting.
static void service_for(uint32_t duration_ms) {
    uint64_t end = time_us_64() + (uint64_t)duration_ms * 1000u;
    while (time_us_64() < end) {
        motor_update();
        tk_dly_tsk(1);
    }
    motor_update();
}
#endif

void motor_task(INT stacd, void *exinf) {
    (void)stacd; (void)exinf;

#if ENABLE_DEMO && !APP_TEST
    // Lift wheels: after 5 seconds this starts automatically, once.
    service_for(5000);
    motor_run_for(40.0f, 40.0f, 1000);   // Forward for one second.
    service_for(1000);
    motor_straight_for(DEMO_DUTY_PERCENT, DEMO_STRAIGHT_MS);
    service_for(DEMO_STRAIGHT_MS);
    motor_stop();
    service_for(2000); // Settling delay does not verify standstill.
    motor_run_for(-40.0f, -40.0f, 1000); // Reverse for one second.
    service_for(1000);
    service_for(DEMO_SETTLE_MS);

    motor_left_for(DEMO_DUTY_PERCENT, DEMO_LEFT_MS);
    service_for(DEMO_LEFT_MS);
    motor_stop();
    service_for(DEMO_SETTLE_MS);

    motor_right_for(DEMO_DUTY_PERCENT, DEMO_RIGHT_MS);
    service_for(DEMO_RIGHT_MS);
    motor_stop();
    service_for(DEMO_SETTLE_MS);

    motor_u_turn_for(DEMO_DUTY_PERCENT, DEMO_U_TURN_MS);
    service_for(DEMO_U_TURN_MS);
    motor_stop();
#endif

    while (true) {
        motor_update(); // Required for timed stopping.
        tk_dly_tsk(1);
    }
}