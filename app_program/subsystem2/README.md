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

## Encoder integration

- `drv_encoder.c/.h`: x4 quadrature on GP4/5 (left) and GP16/17 (right).
- `app_program/gpio_irq.c`: one core-0 IO_IRQ_BANK0 dispatcher, Echo first and
  encoders second. Both sources clear only their own edge bits. `us_init()`
  serialises registration and encoder startup; standalone calibration reuses
  the driver without starting ultrasonic.
- Calibration: 2900 x4 counts/wheel revolution; 63 mm diameter; 100 mm track.
  Right raw count is inverted so both forward counts are positive.
- Motor telemetry now contains measured signed centre travel, speed, cumulative
  encoder heading, counts and invalid-transition counters. `ODO:` prints these
  once per second. Distance is signed centre travel, not total path length;
  heading is an encoder estimate, not an absolute compass heading.
- Readings stay invalid before encoder initialisation or after any ambiguous
  transition (reset required). A lost snapshot also publishes invalid rather
  than blocking the motor loop. Any motion request with invalid encoder feedback
  is rejected with a reset-only motor stop. Valid counts do not prove a disconnected encoder
  is healthy; powered-motion stall detection is not implemented yet.
- Current configuration restores normal line following (`ROBOT_MOTION_TEST=0`,
  `ROBOT_DRIVE_ENABLE=1`). Motion can start automatically after healthy startup.
  Ultrasonic stopping and obstacle scanning are enabled. The optional GP20-armed
  powered test remains available by setting `ROBOT_MOTION_TEST=1`; see
  `docs/POWERED_MOTION_TEST.md`.
  One wheel revolution is ~198 mm of wheel travel; both forward one turn
  should publish ~198 mm centre travel and near-zero heading.

## Encoder-based motor feedback

`encoder_motor_control.c` now runs in the normal motor-owner loop before PWM
commands. It compares each wheel's progress every 100 ms and applies a bounded
extra PWM trim to the slower wheel. It respects the nominal steering ratio,
reverse/pivot signs, and zero-duty wheels. A changed nominal steering command
resets the synchronisation window; a safety stop resets all trim history.

Each moving wheel is also monitored for lack of encoder progress (1000 ms)
and wrong-direction movement. Either condition requests a reset-only motor
stop. Invalid encoder feedback also prevents motion. The existing physical
right-wheel gain is retained; feedback trim is additional and bounded.

All tuning is in `motor_config.h`: counts/revolution, wheel diameter, track,
forward signs, sync enable/window/gain/max trim, progress and stall thresholds,
static right-wheel gain, and independent distance/turn target scales (1000 =
nominal). `encoder_distance_target_counts()` and `encoder_turn_target_counts()`
provide signed geometry-to-count conversion; the optional powered test uses
these same helpers and its distance/angle/duty/timeout/settling settings live
in `motor_config.h` too.

This is relative wheel synchronisation, not an absolute mm/s speed PID. Actual
speed still varies with battery/load, and encoder odometry still assumes no
slip. Automatic bypass manoeuvres and rear clearance sensing are not enabled.

See `docs/ROBOT_INTEGRATION.md` for the bring-up checklist.
