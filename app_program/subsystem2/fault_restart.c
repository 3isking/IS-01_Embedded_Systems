#include "../app.h"
#include "../robot_config.h"
#include "../robot_state.h"
#include "drv_motor.h"
#include "fault_restart.h"
#include "fault_ack_policy.h"
#include "fault_auto_policy.h"

_Static_assert(ROBOT_AUTO_RECOVERY_ENABLE == 0 || ROBOT_AUTO_RECOVERY_ENABLE == 1,
               "ROBOT_AUTO_RECOVERY_ENABLE must be 0 or 1");
_Static_assert(ROBOT_AUTO_RECOVERY_MAX <= 0xffffu && ROBOT_AUTO_RECOVERY_DELAY_MS > 0 &&
               ROBOT_AUTO_RECOVERY_CLEAR_MS > 0, "Invalid automatic recovery configuration");

#define WATCHDOG_SCRATCH0 0x4005800cu /* survives watchdog reset, 0 at power-on */

static FaultAckButton ack;
static FaultAutoRecovery autorec;
static unsigned attempts; /* consecutive automatic reboots preceding this boot */
static bool exhausted_reported;

void fault_restart_init(void)
{
    ack = (FaultAckButton){0};
    autorec = (FaultAutoRecovery){0};
    exhausted_reported = false;
    attempts = fault_auto_decode(in_w(WATCHDOG_SCRATCH0));
    gpio_set_pin(ROBOT_ACK_BUTTON_PIN, GPIO_MODE_IN);
    clr_w(GPIO(ROBOT_ACK_BUTTON_PIN), GPIO_PDE);
    set_w(GPIO(ROBOT_ACK_BUTTON_PIN), GPIO_PUE);
    if (ROBOT_AUTO_RECOVERY_ENABLE)
        tm_printf((UB*)"RESTART: automatic recovery ON: reboot after %u ms motor/system fault stop, %u of %u consecutive attempts used. GP%u hold is the manual fallback.\n",
                  (UINT)ROBOT_AUTO_RECOVERY_DELAY_MS, (UINT)attempts,
                  (UINT)ROBOT_AUTO_RECOVERY_MAX, (UINT)ROBOT_ACK_BUTTON_PIN);
    else
        tm_printf((UB*)"RESTART: GP%u fault acknowledgement: release, then hold 1 second while fault-stopped. Full reboot; normal startup can resume motion.\n",
                  (UINT)ROBOT_ACK_BUTTON_PIN);
}

static void reboot(unsigned next_attempts, const char *reason)
{
    /* Called by the PWM owner only, with a latched stop and zero commands.
     * Reboot instead of racing cross-core encoder resets or selectively
     * erasing controller latches. Distance/heading and all task state reset. */
    motor_stop();
    robot_request_stop(ROBOT_FAULT_SYSTEM);
    out_w(WATCHDOG_SCRATCH0, fault_auto_encode(next_attempts));
        tm_printf((UB*)"RESTART: %s stop=0x%x; motors OFF. Rebooting; position history discarded. Startup may re-arm automatically.\n",
              reason, (UINT)robot_stop_latched());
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

void fault_restart_poll(bool fault_stopped, bool moving)
{
    UW now = robot_now_ms();
    /* Manual acknowledgement is a human decision: it starts a fresh budget. */
    if (fault_ack_step(&ack, fault_stopped,
                       gpio_get_val(ROBOT_ACK_BUTTON_PIN) == 0, now))
        reboot(0, "GP21 acknowledged");
    if (!ROBOT_AUTO_RECOVERY_ENABLE) return;

    if (fault_auto_healthy(&autorec, moving && !fault_stopped, ROBOT_MOTOR_PERIOD_MS,
                           ROBOT_AUTO_RECOVERY_CLEAR_MS) && attempts) {
        attempts = 0;
        out_w(WATCHDOG_SCRATCH0, fault_auto_encode(0));
        tm_printf((UB*)"RESTART: %u ms fault-free driving; automatic recovery budget reset.\n",
                  (UINT)ROBOT_AUTO_RECOVERY_CLEAR_MS);
    }

    /* Sensor-only stops (line/range) recover through the controller's own
     * healthy-data dwell; rebooting would not help and could loop. */
    bool permanent = fault_stopped &&
                     (robot_stop_latched() & (UB)~ROBOT_SENSOR_FAULTS) != 0;
    if (!fault_auto_due(&autorec, permanent, now, ROBOT_AUTO_RECOVERY_DELAY_MS)) return;
    if (attempts >= ROBOT_AUTO_RECOVERY_MAX) {
        if (!exhausted_reported) {
            exhausted_reported = true;
            tm_printf((UB*)"RESTART: automatic recovery exhausted (%u consecutive). Staying stopped: fix the cause, then hold GP%u or power-cycle.\n",
                      (UINT)attempts, (UINT)ROBOT_ACK_BUTTON_PIN);
        }
        return;
    }
    reboot(attempts + 1, "automatic recovery");
}
