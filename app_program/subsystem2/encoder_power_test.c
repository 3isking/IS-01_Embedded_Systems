/* Standalone powered encoder isolation. No autonomous movement or printf in
 * the powered loop. Software deadlines require this task to keep executing;
 * this is NOT an independent hardware motor cutoff. Keep power disconnectable. */
#include "drv_encoder.h"
#include "drv_motor.h"
#include "motor_config.h"
#include "encoder_power_test_policy.h"
#include "../robot_config.h"
#include "../robot_state.h"
#include "../subsystem5/s5_config.h"

static void finish(void)
{
    motor_stop();
    tm_printf((UB*)"ENCODER POWER: motors OFF; test ended. Reset required, no automatic restart.\n");
    for (;;) tk_slp_tsk(TMO_FEVR);
}

/* A button held at boot or after a run must not arm the next motor. */
static void await_hold(void)
{
    unsigned released_ms = 0, held_ms = 0;
    while (released_ms < 100u) {
        released_ms = gpio_get_val(ROBOT_CAL_BUTTON_PIN) ? released_ms + 5u : 0;
        tk_dly_tsk(5);
    }
    while (held_ms < 300u) {
        held_ms = gpio_get_val(ROBOT_CAL_BUTTON_PIN) == 0 ? held_ms + 5u : 0;
        tk_dly_tsk(5);
    }
}

static const char *motor_name(unsigned motor)
{
    return motor >= 2u ? "BOTH GP8/9+GP10/11" :
           motor ? "RIGHT GP10/11" : "LEFT GP8/9";
}

static const char *input_name(unsigned mask)
{
    return mask == 3u ? "BOTH GP4/5+GP16/17" :
           mask == 2u ? "RIGHT GP16/17" : "LEFT GP4/5";
}

static void report(unsigned motor, unsigned input, EncoderPowerTestResult result,
                   UW elapsed, const EncoderReading *before, const EncoderReading *after)
{
    static const char *const reasons[] = {"RUNNING", "BUTTON_RELEASED", "TIME_LIMIT",
        "ENCODER_INVALID", "LOOP_LATE", "NO_ENCODER_PROGRESS", "COMMAND_FAILED"};
    tm_printf((UB*)"ENCODER POWER: motor=%s expected_input=%s duty=%u/%u result=%s elapsed=%u ms read_status=%u valid=%u invalid_left=%u invalid_right=%u count_left=%d->%d count_right=%d->%d\n",
        motor_name(motor), input_name(input),
        encoder_power_test_left_duty(motor), encoder_power_test_right_duty(motor),
        reasons[result], elapsed, (UINT)after->read_status, (UINT)after->valid,
        after->left_invalid, after->right_invalid, before->left_count, after->left_count,
        before->right_count, after->right_count);
    tm_printf((UB*)"ENCODER POWER: read_status 0=NOT_READY 1=OK 2=CAPTURE_INVALID 3=SNAPSHOT_BUSY; counters unavailable for 0/3.\n");
    for (unsigned wheel = 0; wheel < 2; ++wheel) {
        EncoderCaptureFault f;
        if (encoder_capture_fault(wheel, &f))
            tm_printf((UB*)"ENCODER: %s first invalid t=%u us prev=%u captured=%u cause=%u edges=0x%08x count=%d\n",
                wheel ? "RIGHT" : "LEFT", f.timestamp_us, f.previous_phase,
                f.captured_phase, f.causes, f.edge_bits, f.count_before);
    }
}

void encoder_power_test_task(INT stacd, void *exinf)
{
    (void)stacd; (void)exinf;
    gpio_set_val(S5_SERVO_PIN, 0);
    gpio_set_pin(S5_SERVO_PIN, GPIO_MODE_OUT);
    gpio_set_pin(ROBOT_CAL_BUTTON_PIN, GPIO_MODE_IN);
    clr_w(GPIO(ROBOT_CAL_BUTTON_PIN), GPIO_PDE);
    set_w(GPIO(ROBOT_CAL_BUTTON_PIN), GPIO_PUE);
    ER er = encoder_init(); /* task is pinned to processor 1 (hardware core 0) */
    if (er < E_OK || !motor_init() || !motor_claim_owner()) {
        tm_printf((UB*)"ENCODER POWER: initialization failed (encoder=%d); no run.\n", er);
        finish();
    }
    motor_stop();
    tm_printf((UB*)"ENCODER POWER: WHEELS LIFTED ONLY. No navigation or ultrasonic protection. pairs_swapped=%u max=%u ms per phase (LEFT 16/0, RIGHT 0/16, BOTH 16/16, BOTH 16/20).\n",
        (UINT)ROBOT_ENCODER_TEST_PAIRS_SWAPPED, ENCODER_POWER_TEST_DURATION_MS);
#if !ROBOT_DRIVE_ENABLE || APP_TEST
    tm_printf((UB*)"ENCODER POWER: inhibited by ROBOT_DRIVE_ENABLE=0 or APP_TEST=1.\n");
    finish();
#endif
    for (unsigned motor = 0; motor < ENCODER_POWER_TEST_PHASES; ++motor) {
        unsigned input = encoder_power_test_inputs(motor, ROBOT_ENCODER_TEST_PAIRS_SWAPPED);
        tm_printf((UB*)"ENCODER POWER: next motor=%s expected_input=%s duty=%u/%u. Secure BOTH wheels clear; release GP20, then HOLD GP20 to run. Release stops. Keep power disconnect accessible.\n",
            motor_name(motor), input_name(input),
            encoder_power_test_left_duty(motor), encoder_power_test_right_duty(motor));
        await_hold();
        EncoderReading before, after;
        encoder_read(&before);
        after = before;
        UW start = robot_now_ms(), last = start;
        uint32_t progress_at[2] = {start, start};
        W progress_count[2] = {before.left_count, before.right_count};
        EncoderPowerTestResult result;
        for (;;) {
            UW now = robot_now_ms();
            encoder_read(&after);
            for (unsigned wheel = 0; wheel < 2; ++wheel) {
                if (!(input & (1u << wheel))) continue;
                W count = wheel ? after.right_count : after.left_count;
                /* Unsigned subtraction handles signed encoder-count wrap. */
                W delta = (W)((UW)count - (UW)progress_count[wheel]);
                if (delta >= 2 || delta <= -2) {
                    progress_at[wheel] = now;
                    progress_count[wheel] = count;
                }
            }
            result = encoder_power_test_check(gpio_get_val(ROBOT_CAL_BUTTON_PIN) == 0,
                after.valid, now - start, now - last,
                encoder_power_test_progress_age(input, now, progress_at));
            if (result != EPT_RUNNING) break;
            last = now;
            if (!motor_run_for(encoder_power_test_left_duty(motor),
                               encoder_power_test_right_duty(motor),
                               ENCODER_POWER_TEST_MAX_GAP_MS)) {
                result = EPT_COMMAND_FAILED;
                break;
            }
            tk_dly_tsk(ENCODER_POWER_TEST_POLL_MS);
        }
        motor_stop(); /* Always stop BEFORE formatting or printing. */
        report(motor, input, result, robot_now_ms() - start, &before, &after);
        if (result != EPT_COMPLETE) finish();
        tk_dly_tsk(1000); /* settle, then a fresh release/hold for the next phase */
    }
    finish();
}
