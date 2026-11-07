# Wheels-lifted powered encoder isolation

This is a standalone diagnostic, NOT a driving mode. Secure the chassis so
BOTH wheels are clear, keep hands/cables away and motor power disconnectable.
The phases are LEFT 16/0, RIGHT 0/16, BOTH 16/16, then BOTH 16/20
(nominal left/right PWM percent), each explicitly button-armed.
No line, range, scan, terrain or navigation tasks run. A clean result here does
not rule out interrupt contention in the full application.

## Configuration (`app_program/robot_config.h`)

- `ROBOT_ENCODER_POWER_TEST=1`: selects this mode instead of normal startup.
- `ROBOT_ENCODER_CALIBRATION=0` and all other diagnostic modes must be 0.
- `ROBOT_ENCODER_TEST_PAIRS_SWAPPED=0`: original wiring; left motor's encoder
  is on GP4/5, right motor's encoder is on GP16/17.
- Set `ROBOT_ENCODER_TEST_PAIRS_SWAPPED=1` ONLY when those signal pairs are
  physically exchanged. This labels/selects the expected feedback input; it
  does not remap pins or change direction settings.
- `ROBOT_DRIVE_ENABLE=0` or `TEST=1` inhibits movement.

Build with `wsl bash tools/vscode/build.sh` on Windows. Flash the fresh UF2.
The normal firmware filename is reused, so verify the `ENCODER POWER:` boot
banner, not just its filename. Do not flash an older normal-navigation image
while signal pairs are swapped.

## Procedure

1. Begin with original wiring and pairs_swapped=0. Power up with wheels lifted.
2. Read the banner: LEFT motor GP8/9 is tested first.
3. Release GP20 for at least 100 ms, then press and HOLD for at least 300 ms.
4. Only the left motor runs at nominal 16% PWM (not measured speed). Release
   GP20 to stop early. A run lasts at most 3 seconds under normal scheduling.
5. After a completed run and 1 second settling, repeat the release/hold for
   RIGHT motor GP10/11. After that run, release/hold again for BOTH at 16/16,
   then once more for BOTH at 16/20. The latter covers the higher right duty
   seen before full-application failures. No feedback trim runs in this test.
   Each phase has its own 3 second limit; holding through a phase boundary
   does not start the next phase. The right-motor 1.10 duty gain still applies.
   BOTH checks encoder progress independently: one moving wheel cannot hide
   missing feedback on the other.
6. Fault, early release, missing encoder progress for 1 second, late task cycle,
   or rejected command ends the entire test. Reset to repeat; no auto restart.
7. Capture `ENCODER POWER:` and `ENCODER:` lines. All detailed printing occurs
   with motors stopped. Read-status 0/3 means counters are unavailable, not zero.
8. If needed, power OFF, exchange only A/B signal pairs preserving A-to-A and
   B-to-B, set pairs_swapped=1, rebuild/flash, and repeat with wheels lifted.

A transition fault that follows the physical encoder/cable suggests that path;
a fault staying on the same GPIO input suggests its connection/input/capture
path. One clean run is not proof of a repair. Direction is not checked in this
isolation mode because swapped inputs may have inverted normalised signs.
This test is not encoder calibration and does not update counts-per-revolution.

## Limitations and restoration

The 5 ms loop checks the button and encoder and stops on the first observed
invalid reading. The driver does NOT have an independent hardware cutoff:
software time limits and release-to-stop need the task to keep executing.
A stalled CPU/task can leave PWM on. Keep physical power disconnectable.

After testing, power OFF and restore original encoder signal wiring. Set
`ROBOT_ENCODER_POWER_TEST=0`, `ROBOT_ENCODER_TEST_PAIRS_SWAPPED=0`, rebuild and
flash before any normal ground driving. Keep normal encoder safety enabled.

Host stop-policy test:

```sh
cc -std=c11 -Wall -Wextra -Werror testing/subsystem2/test_encoder_power_test_policy.c -o /tmp/test_encoder_power
/tmp/test_encoder_power
```

This covers policy branches, not real GPIO, motor timing or physical safety.
