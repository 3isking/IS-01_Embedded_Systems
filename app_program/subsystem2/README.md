# Subsystem 2: motor control (Buddy 2)

`motor_task` (priority 12, core 1, 10 ms) is the **only** task that writes
motor PWM (GP8/9 = slice 4, GP10/11 = slice 5). Each cycle it:

1. takes a RobotState snapshot (line, range, terrain, faults, stop latch);
2. runs `robot_control_step()` (`app_program/robot_control.c`, host-tested);
3. re-checks the stop latch, then issues a 30 ms timed command, or stops.

If the task stalls, the timed command expires and the wheels stop. Other tasks
cannot command movement: driver calls from non-owner tasks are rejected, and
`motor_stop()` from another task becomes a latched stop request
(`robot_request_stop()`), which also wakes `motor_task` immediately.

Sensor-only `FAULT_STOP` (line/ultrasonic) now auto-recovers after 1 s of
continuously fresh, healthy line and CLEAR range, with at least 3 distinct
range updates. A new fault, blocked path or disabled drive prevents recovery.
**Motion may restart automatically** after that dwell. Motor/watchdog, system
and optional terrain hard stops remain reset-only. The motor task never feeds
its local sensor-fault history back into the shared stop flag.

- `drv_motor.c/.h` — PWM driver (unchanged API), plus owner enforcement and a
  hard duty inhibit when `ROBOT_DRIVE_ENABLE` is 0 or in `TEST=1` builds.
- `motor_config.h` — pins and polarity. Verify polarity with wheels lifted.
- `task_motor.c` — integrated control loop and loop-timing statistics.

Not implemented (needs hardware data): encoder capture on GP4/5/16/17, wheel
geometry, speed PID, measured distance. Telemetry therefore reports duty %,
and `odo.valid` stays 0. Calibrated turns for barcodes/bypass depend on this.

See `docs/ROBOT_INTEGRATION.md` for the bring-up checklist.
