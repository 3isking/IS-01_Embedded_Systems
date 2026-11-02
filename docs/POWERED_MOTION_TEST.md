# One-shot powered encoder test

Optional profile: set `ROBOT_MOTION_TEST=1`, `ROBOT_DRIVE_ENABLE=1`, standalone
encoder calibration OFF. Normal operation currently has `ROBOT_MOTION_TEST=0`. Only motor control and ultrasonic/encoder sensing
start. No line following, WiFi or obstacle scans during the test. The ultrasonic
servo may centre at startup; it does not sweep in response to a test abort.

## Starting

1. First lift the wheels. Flash the UF2 and power/reset the robot.
2. Wait for valid encoders, zero invalid transitions, and healthy fresh CLEAR
   ultrasonic readings. Release GP20, then press GP20 to arm. The button must
   be stable for 50 ms. Holding it at boot cannot start the test. Starting does
   not require a serial monitor or USB connection.
3. The test drives both wheels forward until each has advanced ~1465 counts
   (100 mm), independently stopping each wheel when its target is reached.
4. Stop both wheels for 1000 ms. Take new encoder origins after coast-down.
5. Turn LEFT in place: left wheel reverse, right wheel forward, ~1151 counts
   per wheel (90 degrees nominal), independently stopping at each target.
6. Stop/settle for 1000 ms, then remain stopped at DONE. Reset to repeat.
7. After the lifted check, repeat on a flat, clear floor and measure actual
   forward travel and angle. Wheel slip/coasting means count targets alone do
   not guarantee exact physical distance/angle. Encoder yaw isn't independent
   evidence of the real angle: measure it externally with tape/protractor.

Clear space around the WHOLE robot is required: the single forward ultrasonic
sensor cannot see rear/side obstacles during a pivot. Keep power accessible.
A second debounced GP20 press aborts active movement/settling; this is a software
abort, not a hardware emergency stop. Power removal remains the fallback.

## Protection and logs

- Ultrasonic must remain fresh, healthy and CLEAR throughout; blocked, faulty,
  or stale range aborts instead of resuming after clearance.
- Invalid encoder feedback or existing stop requests abort.
- Wrong-direction/progress thresholds, stall timeout, PWM duty, movement
  timeout, settling time, target distance/angle and distance/turn scales are
  all configurable in `app_program/subsystem2/motor_config.h`.
- Defaults: more than 8 reverse counts aborts; each moving wheel must progress
  at least 2 counts within 1000 ms; each movement has an 8000 ms timeout.
- The existing motor-owner, loop-gap and driver output checks remain active.
- Aborts are reset-only. No automatic repeat or autonomous bypass follows.
- Duty is nominal 16%, with the existing 10% right-wheel trim still applied.
- `MOTION TEST:` logs phases and target progress; `ODO:` logs measured data.
  Abort reason: 1 disabled, 2 encoder feedback, 3 range, 4 stop request/second
  button press, 5 timeout, 6 stall, 7 wrong direction.

Host tests validate policy and simulated encoder/interrupt behaviour; actual
powered motion and stopping distances require the hardware checks above.
