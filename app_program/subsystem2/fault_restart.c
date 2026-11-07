#include "../app.h"
#include "../robot_config.h"
#include "../robot_state.h"
#include "drv_motor.h"
#include "fault_restart.h"
#include "fault_ack_policy.h"

static FaultAckButton ack;

void fault_restart_init(void)
{
    ack = (FaultAckButton){0};
    gpio_set_pin(ROBOT_ACK_BUTTON_PIN, GPIO_MODE_IN);
    clr_w(GPIO(ROBOT_ACK_BUTTON_PIN), GPIO_PDE);
    set_w(GPIO(ROBOT_ACK_BUTTON_PIN), GPIO_PUE);
    tm_printf((UB*)"RESTART: GP%u fault acknowledgement: release, then hold 1 second while fault-stopped. Full reboot; normal startup can resume motion.\n",
              (UINT)ROBOT_ACK_BUTTON_PIN);
}

void fault_restart_poll(bool eligible)
{
    if (!fault_ack_step(&ack, eligible,
                       gpio_get_val(ROBOT_ACK_BUTTON_PIN) == 0, robot_now_ms())) return;
    /* Called by the PWM owner only, with a latched stop and zero commands.
     * Reboot instead of racing cross-core encoder resets or selectively
     * erasing controller latches. Distance/heading and all task state reset. */
    motor_stop();
    robot_request_stop(ROBOT_FAULT_SYSTEM);
    tm_printf((UB*)"RESTART: GP%u acknowledged stop=0x%x; motors OFF. Rebooting; position history discarded. Startup may re-arm automatically.\n",
              (UINT)ROBOT_ACK_BUTTON_PIN, (UINT)robot_stop_latched());
    tk_dly_tsk(100); /* best-effort USB log drain with PWM already zero */
    motor_stop();

    /* RP2040 normal-flash watchdog reboot, matching Pico SDK's
     * watchdog_reboot(0,0,0): disable, clear scratch4 boot target, select all
     * reset domains except oscillators, then force reset. AIRCR alone is not
     * used: CPU-only reset can leave PWM/peripheral state behind.
     * Registers: watchdog 0x40058000; PSM WDSEL 0x40010008. */
    out_w(0x4005b000u, 0x40000000u); /* atomic CLEAR watchdog CTRL.ENABLE */
    out_w(0x4005801cu, 0);           /* scratch4: normal flash boot */
    out_w(0x40012008u, 0x0001fffcu); /* atomic SET WDSEL, exclude ROSC/XOSC */
    out_w(0x4005a000u, 0x80000000u); /* atomic SET watchdog CTRL.TRIGGER */
    for (;;) { /* reset must complete; never return to movement */ }
}
