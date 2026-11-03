/* Standalone calibration reuses the production x4 encoder driver.
 * No ultrasonic/motor tasks are started in this mode. */
#include "drv_encoder.h"
#include "motor_config.h"
#include "../subsystem5/s5_config.h"

void encoder_calibration_task(INT stacd, void *exinf)
{
    (void)stacd; (void)exinf;
    gpio_set_val(S5_SERVO_PIN, 0);
    gpio_set_pin(S5_SERVO_PIN, GPIO_MODE_OUT);
    ER er = encoder_init();
    for (;;) {
        if (er < E_OK) {
            tm_printf((UB*)"ENCODER: init failed (%d); motors disabled\n", er);
        } else {
            EncoderReading r;
            encoder_read(&r);
            /* Preserve the raw signs used in the original calibration. */
            tm_printf((UB*)"ENCODER CAL: motors OFF; x4 counts left=%d right=%d invalid=%u/%u valid=%u. Reset to zero; turn each wheel slowly 10 full revolutions.\n",
                      r.left_count * LEFT_ENCODER_FORWARD_SIGN,
                      r.right_count * RIGHT_ENCODER_FORWARD_SIGN,
                      r.left_invalid, r.right_invalid, (UINT)r.valid);
        }
        tk_dly_tsk(1000);
    }
}
