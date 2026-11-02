# Obstacle width scan

Enabled by `S5_USE_SCAN=1` and `S5_SCAN_ON_BLOCK=1` in
`app_program/subsystem5/s5_config.h`. No startup sweep or automatic bypass.

## Current wiring

The existing `S5_BENCH=1` profile uses Trig GP0, Echo GP1 and servo signal
GP17. Mount the ultrasonic sensor on the servo with centre facing forward.
Use a suitable 5 V servo supply, common ground with the Pico, and level-shift
Echo to at most 3.3 V. Never power a servo from a GPIO. Confirm the mechanical
assembly safely permits -60 to +60 degrees before floor testing.

## Sequence

1. Forward filtered range enters BLOCKED at <=30 cm.
2. The ultrasonic owner asserts a dedicated motor inhibit and wakes motor control.
3. Motor control stops both outputs and publishes a zero-duty OBSTACLE_HOLD
   acknowledgement. A 500 ms acknowledgement timeout skips scanning and requests
   a system stop requiring reset.
4. After acknowledgement, wait another 200 ms for coast-down. This confirms
   commanded zero PWM, NOT physical standstill: there is no encoder feedback.
   Increase `S5_SCAN_STOP_SETTLE_MS` if the wheels are still coasting.
5. Sweep -60..+60 degrees, taking three pings per bearing, with finer samples
   around object/background transitions. Keep the robot inhibited throughout.
6. Return to centre and wait for settling, turn servo pulses OFF, and release
   the scan inhibit (forward range is still BLOCKED). Only then print all scan
   points and the beam-corrected width estimate in cm, and store the scan.
   Servo pulses also turn OFF after initial boot centring, so the firmware
   commands servo motion only at boot or during an acknowledged stopped scan.
   If both edges are not visible, echoes are insufficient, or no obstacle is
   found, report width unavailable rather than a fabricated width.
7. Discard pre-scan filter samples and resume forward monitoring. Existing
   obstacle protection still holds motion until three clear filtered readings
   above 35 cm. Fault recovery rules remain unchanged. No bypass is executed;
   any side suggestion in the scan log is informational only.

The width calculation uses an existing calibrated beam half-angle and margin;
this is an estimate, not a precision measurement. Recalibrate for the actual
sensor, servo geometry and target material.

## USB-independent operation

There is no serial-open/DTR condition in scan control. USB console output uses
an in-memory ring and drops messages when full instead of waiting for a host.
Scan movement and return-to-centre happen before scan result logging.

If operation changes when unplugging the USB cable, check the standalone 5 V
sensor/servo supply, Pico supply and common ground. USB may be providing power
or a ground path missing from the battery setup. Compare closing only the serial
monitor (cable still connected) with unplugging the cable; these are different
tests. Servo twitching with motor load can also indicate rail dips or noise.
With pulses off, the servo is not actively holding centre: verify it stays
mechanically forward during normal driving. Fix mechanical drift/power issues
rather than relying on pulse-off to correct them.

## Hardware checks (not covered by host tests)

- First test with wheels lifted. Verify stop precedes servo motion, neither
  wheel is driven during the entire sweep, and the servo recentres afterward.
- Test a measured-width box around 25-30 cm away; compare the logged width
  against a ruler. A sweep takes several seconds.
- Test a wide wall: expect width unavailable if the object fills the sweep.
- Disconnect Echo: expect a safe stop, never clearance inferred from no echo.
- Leave the box in place after scanning: robot must remain stopped. Remove it:
  movement may resume automatically only after healthy forward clearance.
- Confirm motor-stop behaviour on the floor with power immediately accessible.
