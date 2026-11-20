/* Integrated robot startup. No subsystem is allowed to start after a failed
 * initialization. Motor GPIOs are forced LOW before any driver is configured.
 * The motor task owns navigation decisions; network tasks never issue commands.
 */
#include "app.h"
#include "robot_state.h"
#include "robot_config.h"

#if ROBOT_ENCODER_POWER_TEST && (ROBOT_ENCODER_CALIBRATION || ROBOT_ULTRASONIC_DEBUG_ONLY || ROBOT_STRAIGHT_TEST || ROBOT_MOTION_TEST)
#error "Encoder power test must be the only diagnostic mode"
#endif

IMPORT void encoder_calibration_task(INT stacd, void *exinf);
IMPORT void encoder_power_test_task(INT stacd, void *exinf);

EXPORT ID app_start_task(FP entry, PRI pri, UW prc, const char *name)
{
    T_CTSK task = {0};
    task.task = entry;
    task.itskpri = pri;
    task.stksz = TASK_STACK_SIZE;
    task.tskatr = TA_HLNG | TA_RNG3;
#if TK_SUPPORT_SMP
    if (prc) { task.tskatr |= TA_ASSPRC; task.assprc = prc; }
#else
    (void)prc;
#endif
    ID tid = tk_cre_tsk(&task);
    if (tid < E_OK) { CHECK(tid, name); return tid; }
    ER er = tk_sta_tsk(tid, 0);
    if (er < E_OK) {
        tk_del_tsk(tid);
        CHECK(er, name);
        return er;
    }
    return tid;
}

static void startup_failed(const char *what, ER er)
{
    robot_request_stop(ROBOT_FAULT_SYSTEM);
#if ROBOT_ULTRASONIC_DEBUG_ONLY || ROBOT_STRAIGHT_TEST || ROBOT_MOTION_TEST
    tm_printf((UB*)"ultrasonic: startup failed at %s (%d); motors inhibited.\n", what, er);
#else
    tm_printf((UB*)"ROBOT: startup failed at %s (%d). Reset required; motion inhibited.\n", what, er);
#endif
    for (;;) tk_slp_tsk(TMO_FEVR);
}

EXPORT INT usermain(void)
{
    /* Board-audited motor pins; SIO LOW is safe before PWM takes ownership. */
    for (UINT pin = 8; pin <= 11; ++pin) {
        gpio_set_val(pin, 0);
        gpio_set_pin(pin, GPIO_MODE_OUT);
    }
#if ROBOT_ENCODER_POWER_TEST
    /* Dedicated core-0 owner: no autonomous motor, range, IR or scan tasks. */
    ER er = robot_state_init();
    if (er < E_OK) startup_failed("encoder power test state", er);
    ID tid = app_start_task((FP)encoder_power_test_task, 10, TP_PRC1,
                           "encoder_power_test");
    if (tid < E_OK) startup_failed("encoder power test task", tid);
#elif ROBOT_ENCODER_CALIBRATION
    /* Dedicated GPIO IRQ owner; ultrasonic is deliberately not started.
     * Motor pins stay SIO LOW and the motor driver is never initialized. */
    ID tid = app_start_task((FP)encoder_calibration_task, 10, TP_PRC1,
                           "encoder_calibration");
    if (tid < E_OK) {
        tm_printf((UB*)"ENCODER: calibration task failed (%d); motors disabled\n", tid);
    }
#elif ROBOT_ULTRASONIC_DEBUG_ONLY || ROBOT_STRAIGHT_TEST || ROBOT_MOTION_TEST
    /* No telemetry, IR calibration, barcode or terrain tasks.
     * Stationary debug keeps motor pins LOW; straight test starts the owner. */
    ER er = robot_state_init();
    if (er < E_OK) startup_failed("RobotState", er);
    er = subsystem5_init();
    if (er < E_OK) startup_failed("range init", er);
#if (ROBOT_STRAIGHT_TEST || ROBOT_MOTION_TEST) && !ROBOT_ULTRASONIC_DEBUG_ONLY
    er = subsystem2_init();
    if (er < E_OK) startup_failed("motor init", er);
#endif
    er = subsystem5_start();
    if (er < E_OK) startup_failed("range start", er);
#if (ROBOT_STRAIGHT_TEST || ROBOT_MOTION_TEST) && !ROBOT_ULTRASONIC_DEBUG_ONLY
    er = subsystem2_start();
    if (er < E_OK) startup_failed("motor start", er);
#endif
#else
    tm_printf((UB*)"\nROBOT integration: drive=%u test=%u, Robo Pico pin map.\n",
              (UINT)(ROBOT_DRIVE_ENABLE && !APP_TEST), (UINT)APP_TEST);
    ER er = robot_state_init();
    if (er < E_OK) startup_failed("RobotState", er);

#if ROBOT_MANUAL_JUNCTION_AVAILABLE
    er = junction_manual_init();
    if (er < E_OK) startup_failed("junction test input", er);
#endif
    ER (*const init[])(void) = {subsystem2_init, subsystem1_init, subsystem3_init,
                                subsystem4_init, subsystem5_init};
    const char *const names[] = {"motor", "telemetry", "line", "terrain", "range"};
    for (UINT i = 0; i < 5; ++i) {
        er = init[i]();
        if (er < E_OK) startup_failed(names[i], er);
    }
    /* Motor first, but it cannot drive until every sensor is healthy and
     * startup dwell completes. Default/test builds additionally hard-inhibit PWM. */
    ER (*const start[])(void) = {subsystem2_start, subsystem1_start, subsystem3_start,
                                 subsystem4_start, subsystem5_start};
    for (UINT i = 0; i < 5; ++i) {
        er = start[i]();
        if (er < E_OK) startup_failed(names[i], er);
    }
    tm_printf((UB*)"ROBOT: tasks started. Follow WHITE/BLACK calibration prompts; keep wheels lifted.\n");
#if APP_TEST
    subsystem1_test();
    subsystem2_test();
    subsystem3_test();
    subsystem4_test();
    subsystem5_test();
#endif
#endif /* ROBOT_ULTRASONIC_DEBUG_ONLY */
    for (;;) tk_slp_tsk(TMO_FEVR);
    return 0;
}
