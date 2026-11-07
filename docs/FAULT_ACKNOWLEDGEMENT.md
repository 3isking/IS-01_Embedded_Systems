# GP21 fault acknowledgement and restart

GP20 remains the calibration/diagnostic button. GP21 is reserved for normal
operation fault acknowledgement. Hardware assumption: pressing GP21 connects
it to GND (active-low); the firmware enables its internal pull-up. Verify the
board wiring before use. Do not connect a GPIO button to 5 V.

## Operation

1. Wait for `NAV: mode=FAULT_STOP` with a nonzero latched `stop` value and
   zero motor duties. Obstacle scanning must have finished.
2. Release GP21 for at least 100 ms **after** the fault stop.
3. Press and hold GP21 continuously for 1 second. Releasing early cancels it.
4. The motor owner forces PWM to zero, prints `RESTART:`, and triggers a full
   RP2040 watchdog reboot after a best-effort 100 ms USB-output drain.
5. Normal startup repeats. Encoder invalid counters, controller history,
   distance/heading and the prior fault state reset. USB serial can disconnect
   and reconnect; reconnect the serial monitor if necessary.

**Movement can resume automatically after startup checks/dwell when drive is
 enabled. Clear the path before acknowledging; this is not a stationary re-arm
 prompt.** Current preset line calibration loads again; interactive calibration
 would ask for its normal GP20 presses instead.

Holding GP21 at boot, before the fault, or while driving cannot trigger a
restart. Pressing it while moving is ignored: GP21 is NOT an emergency-stop
button. Temporary encoder retry (`stop=0`), `LINE_WAIT`, and `OBSTACLE_HOLD`
are not eligible; they retain their existing recovery policies. A button held
through a reboot cannot produce a restart loop without release/re-press.

This is a full reset, not selective clearing of safety latches. It deliberately
avoids racing the core-0 encoder ISR from the core-1 motor task. It does not
repair an encoder or suppress a recurring fault. Each new fault requires a new
release/hold. Use hardware reset/power for startup failures, CPU hangs or faults
that prevent the motor task running. Standalone encoder calibration/power tests
and the dedicated motion test do not poll GP21.

## Implementation

- `app_program/robot_config.h`: `ROBOT_ACK_BUTTON_PIN=21`.
- `app_program/subsystem2/fault_ack_policy.h`: fresh-release/hold, wrap-safe timing.
- `app_program/subsystem2/fault_restart.c`: GPIO input and watchdog reset sequence.
- `app_program/subsystem2/task_motor.c`: owner-task polling only while fault-stopped.
- `testing/subsystem2/test_fault_restart.c`: fake GPIO/kernel/reset-register test.

Normal firmware is `build_make/mtk3pico_smp1_usb_cdc_wifi_lwip_mqtt.uf2`.
Host tests validate logic/register ordering, not physical button wiring, USB
re-enumeration, motor electrical behaviour, or the hardware reset itself.
