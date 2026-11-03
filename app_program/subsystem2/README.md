# Subsystem 2: motor control (Buddy 2)

## Encoder feedback restored (currently enabled)

`ROBOT_ENCODER_FEEDBACK_ENABLE=1` in `app_program/robot_config.h` restores encoder
sync trim and invalid-feedback/stall/wrong-direction motor stops. Faulty encoder
feedback can therefore stop the robot again; restoring protection does not fix
the underlying encoder/cable problem.

The temporary value 0 remains available for explicit open-loop troubleshooting.
It skips encoder sync trim AND invalid-feedback/stall/wrong-direction motor
stops. The right-wheel static gain and existing line-following duties remain.
Encoder acquisition, error counters and first-capture diagnostics still run;
invalid odometry is never relabelled valid. No unknown counts are invented.

This does **not** mask the generic motor-fault bit: owner/driver rejection,
control-loop gap checks, system stops, line faults and ultrasonic protection
remain active. TEST=1 still inhibits output. The distance/angle motion test
cannot be compiled with encoder feedback disabled. Restore this switch to 1
and rebuild after repairing and pairing encoder feedback.

Only when the bypass is selected, startup prints `WARNING: ENCODER FEEDBACK DISABLED`; NAV includes `encoder_fb=0`
and MQTT status includes `ctl.encoder_fb=0`. A non-test image can drive even
when encoder data is invalid. Stall/wrong-direction protection and active wheel
balancing are unavailable; supervised low-speed checks with wheels lifted first
are required. The underlying encoder/cable problem is not fixed by this bypass.

`motor_task` (priority 12, core 1, 10 ms) is the **only** task that writes
motor PWM (GP8/9 = slice 4, GP10/11 = slice 5). Each cycle it:

1. takes a RobotState snapshot (line, range, terrain, faults, stop latch);
2. runs `robot_control_step()` (`app_program/robot_control.c`, host-tested);
3. re-checks the stop latch, then issues a 30 ms timed command, or stops.

The timed-command deadline is checked when the driver is next serviced; it is
**not an independent hardware PWM watchdog** if the motor task freezes. Other
tasks cannot command movement: driver calls from non-owner tasks are rejected, and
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
- `app_program/gpio_irq.c`: one core-0 IO_IRQ_BANK0 dispatcher, capture-only
  encoders first, then Echo. Both sources clear only their own edge bits. `us_init()`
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
  than blocking the motor loop. With `ROBOT_ENCODER_FEEDBACK_ENABLE=1`, any motion
  request with invalid encoder feedback is rejected with a reset-only motor stop.
  The optional temporary bypass above explicitly opts out. Valid counts do not prove a disconnected encoder
  is healthy; the powered-motion stall check below detects lack of progress.
- Current configuration restores normal line following (`ROBOT_MOTION_TEST=0`,
  `ROBOT_DRIVE_ENABLE=1`). Motion can start automatically after healthy startup.
  Ultrasonic stopping and obstacle scanning are enabled. The optional GP20-armed
  powered test remains available by setting `ROBOT_MOTION_TEST=1`; see
  `docs/POWERED_MOTION_TEST.md`.
  One wheel revolution is ~198 mm of wheel travel; both forward one turn
  should publish ~198 mm centre travel and near-zero heading.

### Encoder capture race fix and first-fault evidence

`lightweight-telemetry-v2 encoder-capture` decodes the acknowledged **latched
rise/fall flags**, not GPIO levels read later in the ISR. Previously an edge
arriving after the flag snapshot but before the live GPIO read could advance
that read early and falsely look like an unobserved two-bit jump. A fake-MMIO
regression injects that exact arrival window: the old driver fails it; the new
driver counts both successive edges once without declaring a fault.

Actual ambiguity still invalidates odometry and produces a reset-only motor
stop. Neither lost counts nor their order are invented. The first bad capture
per wheel is retained until reset, with a hardware-timer timestamp, count,
previous/captured phase and pending edge flags. Normal valid interrupts perform
no additional timer reads and the regular encoder snapshot is unchanged.

A low-priority diagnostic prints once per wheel (retrying a full queue):

```
ENCODER: LEFT invalid capture t=... us prev=... captured=... cause=... [jump=... bothA=... bothB=...] edges=0x... count=...
```

Cause bits: 1 = coalesced two-bit phase change; 2 = both rise and fall latched on
A; 4 = both rise and fall on B. Combinations are possible. These identify the
capture ambiguity, **not** whether its physical cause was electrical noise or
interrupt latency. If the stop persists, capture this first-fault line and
compare wheels-lifted, hand-rotation and powered tests; check GP4/5 left encoder
wiring/ground/signal integrity. Do not just ignore invalid counts.

The cumulative `TIMING` maxima can include startup and do not date an encoder
fault; a large historical gap alone does not establish the cause of this stop.

### Interrupt latency hardening (v3 intent, v4 word-access correction)

RTOS task priority is NOT NVIC interrupt priority. V3 requested USB priority 3
and GPIO priority 2, but the user's hardware readback remained `usb_irq_pri=0`.
The USB shim AND the inherited ARMv6-M BSP `EnableInt_nvic()` used byte accesses
to NVIC IPR. These registers require aligned 32-bit reads/writes on RP2040; each
priority field is eight bits wide but is not byte-accessible. The Pico SDK's
`src/rp2_common/hardware_irq/irq.c` explicitly documents this for both reads and
writes. The old byte-array host mock did not model the restriction.

`lightweight-telemetry-v4 nvic-word` fixes the BSP setter with a locally masked,
32-bit read-modify-write preserving all three neighbouring fields. USB uses
that setter on every enable/re-enable and reads back an aligned priority word.
The corrected host test executes BOTH real paths with word-only fake MMIO,
covering every IRQ/packed field/priority and caller-mask preservation. After
building, `python3 tools/verify_nvic_access.py build_make/<firmware>.elf` also
checks generated ARM routines for forbidden byte/halfword accesses.

The GPIO dispatcher retains capture-only encoders before Echo completion's
kernel call, which can wait on the cross-core kernel lock. Encoder capture
callbacks must never call kernel APIs or print.

`OUTPUT:` should report `usb_irq_pri=3 gpio_irq_pri=2`. GPIO is read live on core
0; USB is the readback from its latest enable/disable. Maximum USB handler+wakeup
elapsed time is `usb_irq_max` (including preemption). Verify the priorities in
the motor-inhibited TEST=1 image BEFORE powered tests. This does not eliminate
global interrupt masking, electrical noise, or arbitrarily close A/B edges, and
does not establish that the observed left encoder fault is fixed. Validate USB
enumeration/throughput and range measurement on hardware after this port fix.

If a `cause=1` / `00 -> 11` capture still occurs, its two pending rising edges
have no recoverable order. Do not guess direction or ignore invalid counts.
Compare the separately built no-WiFi image, and test encoder signals with motors
inhibited/slow hand rotation versus powered motion (power off before inspecting
wiring). Persistent faults need signal-integrity investigation or hardware-paced
PIO capture, not just a higher tolerated-error threshold.

## Encoder-based motor feedback

With `ROBOT_ENCODER_FEEDBACK_ENABLE=1`, `encoder_motor_control.c` runs in the
normal motor-owner loop before PWM commands. It compares each wheel's progress every 100 ms and applies a bounded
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
