# RoboCar integration guide

Branch `RobotIntegration`. Source of truth for wiring: the Week 6 report,
section 2 (Robo Pico pin map). Decisions follow Tribunal 1 (CR1 compact data,
obstacle stop top priority, telemetry lowest priority and outbound only).

## Temporary ultrasonic test bypass

**Obstacle protection is currently OFF:**
`ROBOT_ULTRASONIC_STOP_ENABLE = 0` in `app_program/robot_config.h`.
Range readings and faults remain visible in telemetry, but cannot inhibit
startup, stop motion, or prevent line-fault recovery. Line, motor/watchdog
and system protections remain active. A startup console warning identifies
this test build. Test with wheels lifted or in a clear area.

Servo scans/PWM are also temporarily disabled (`S5_USE_SCAN = 0`,
`S5_SCAN_STARTUP = 0` in `app_program/subsystem5/s5_config.h`). GP17 is
held LOW; servo power is not switched off. Power off before disconnecting
or inspecting a thrashing servo. Motor settings and pins are unchanged.

Set the switch back to **1**, rebuild and flash to restore ultrasonic stopping.
The stop/recovery descriptions below apply with that switch enabled.

## What is integrated

| Requirement | Status in this firmware |
|---|---|
| FR1 autonomous, no remote navigation | ✅ MQTT is publish-only (subscription removed). No input changes motion. |
| FR2 line following | ✅ 3-sensor ADC (GP26–28), calibrated, P-steering at 10 ms. **Speed is duty %, not cm/s** (no encoders). |
| FR3/FR4 barcode + turns | ❌ Not implemented: barcode grammar/finish pattern not agreed (A8/A9). One-sided edge → 300 ms straight observation before turning; both-black → bounded straight crossing (250 ms), then stop until a fresh usable line reading. No barcode-directed turns. |
| FR5/FR6 hump detect/height | ⚠️ Terrain task runs and publishes, but height stays **invalid** until encoder odometry exists. |
| FR7 obstacle ≥30 cm | ✅ HC-SR04 (currently configured GP0/GP1; wiring selection preserved), median filter, BLOCKED ≤30 cm → obstacle hold until fresh CLEAR. |
| FR8–FR10 scan, bypass, reacquire | ⚠️ Servo scan exists; automatic obstacle scans are disabled pending stopped acknowledgement. Bypass/reacquisition are not implemented. |
| FR11 telemetry ≥5 Hz | ✅ 200 ms status JSON + event queue (needs `NET=lwip MQTT=1`). |
| FR12 stop paths | ✅ Stop flag + wakeup; stale line (>60 ms) or CLEAR range (>350 ms), line lost >300 ms and sensor faults stop motion. Sensor-only faults recover after a 1 s healthy-data dwell; motor/watchdog/system hard stops remain reset-only. Timed PWM commands (30 ms) expire if the motor task stalls. |
| FR13 finish | ❌ Pattern not agreed; robot stops on ambiguity instead. |

Missing pieces need hardware/course decisions, not code guesses:
encoders + wheel geometry (Buddy 2), barcode alphabet + finish (Buddy 3),
servo calibration + bypass geometry (Buddy 5), real hump limit (Buddy 4).

## Architecture

```
line_sensors (14, core0) ─┐
us_task      (16, any)   ─┼─▶ RobotState (Mstate mutex, TMO_POL) ─▶ motor_task (12, core1) ─▶ PWM GP8–11
terrain_task (18, any)   ─┘          ▲    stop flag + tk_wup_tsk ──┘       sole PWM writer
                                     └── snapshot ── WiFi task (4) ─▶ MQTT robot/IS01/telemetry
```

* `app_program/robot_control.c` — pure policy (no RTOS), host-tested.
* `app_program/robot_state.c` — RobotState, fault byte, stop latch, clock.
* Only `motor_task` can command PWM; other callers are rejected, and
  `motor_stop()` from any other task becomes a latched stop request.
* Startup: motor pins forced LOW before anything else; any init failure
  halts with motion inhibited.

## Safety defaults

* `ROBOT_DRIVE_ENABLE 0` in `app_program/robot_config.h` → PWM duty is
  rejected by the driver itself. `TEST=1` builds are always inhibited.
* With drive enabled, initial launch requires `ROBOT_START_DWELL_MS` (500 ms)
  of fresh, healthy line **and** CLEAR range.
* **Sensor-only FAULT_STOP automatically resumes** after
  `ROBOT_SENSOR_RECOVERY_MS` (1000 ms) of fresh, healthy line + CLEAR range,
  with at least `ROBOT_SENSOR_RECOVERY_SAMPLES` (3) distinct range updates.
  A blocked path, stale/invalid data, interrupted control loop or disabled drive
  prevents recovery. Motor/watchdog/system and optional terrain hard stops
  still require a **local reset**. Test auto-resume with wheels secured off ground.
* Duties in `robot_config.h` are bring-up guesses. Tune on lifted wheels.

## Steering and crossroads tuning

GP26/GP27 straddle the tape; GP28 is barcode-only. Edge corrections now
use a minimum 18% differential (36% outer / 0% inner at the weakest edge),
with proportional gain 32. A 30% differential now engages a 48–53% outer /
0% inner pivot immediately, rather than waiting for 60%. Sensor and motor
periods are 5 ms (200 Hz); measure actual loop jitter on target.
Outside the crossing exit hold, both-white restores 18% straight cruise.

A new one-sided edge starts `ROBOT_JUNCTION_OBSERVE_MS` (300 ms) of straight
cruise before steering is allowed. This gives the other sensor time to reach
a junction crossbar. Both-black during observation cancels the pending turn
and immediately enters straight crossing; there is no stopped junction pause.
If the edge remains one-sided for 300 ms, normal steering resumes. Centring
resets observation. This also delays real bends: the two sensors cannot know
whether the initial edge is a curve or a junction. Validate on tight bends.
Safety checks continue every cycle; the delay is not a blocking sleep.
Both-black drives straight at cruise for at most
`ROBOT_CROSSING_MAX_MS` (250 ms). Persistent black then
holds zero output until a fresh FOUND reading; it does not repeatedly retry.
On exit, a 40 ms straight hold from the last both-black observation prevents
brief trailing side-branch edges from commanding a turn. This hold never
extends the 250 ms crossing allowance and never overrides stop checks.
Startup and sensor-fault recovery still require FOUND, not both-black.
Two sensors cannot distinguish a crossroads from every wide bend or finish
mark. Test crossroads and wide bends at low speed; adjust the timeout to
measured crossing time, not an assumed distance (there are no encoders).

## Bring-up checklist (do in order)

1. **Board audit (A17):** open the GP28 battery-sense link; Echo through the
   10 k/15 k divider (measure ≤3.3 V); HC-SR04 on verified 5 V; common GND.
2. **Accelerometer:** the driver checks `WHO_AM_I = 0x49` (LSM303D). The report
   says GY-511/LSM303DLHC (accelerometer at 0x19) — if that is the real part
   the terrain task stays invalid; a DLHC driver is required.
3. Build `Pico: Build` (Ctrl+Shift+B), flash, open USB serial 115200.
4. Follow the `LINE:` prompts. Put all three sensors over WHITE and press the
   **GP20** button; then over BLACK and press it again. Each measurement
   starts after the button is released and lasts 1 s; keep the robot still.
   Calibration fails (and inhibits motion) if contrast < 200 counts.
5. Check telemetry/serial: line state 1 (FOUND) with centre on the line,
   range state 1 (CLEAR), mode 1 (DISARMED).
6. Run host tests: `bash tools/test_robot.sh`. Flash `TEST=1` and record results.
7. **Wheels lifted:** set `ROBOT_DRIVE_ENABLE 1`, verify each wheel's forward
   direction (`LEFT/RIGHT_FORWARD_POLARITY` in `subsystem2/motor_config.h`),
   steering sign (sensor right of line → left wheel faster), and that a hand
   in front of the ultrasonic stops both wheels.
8. Only then, on the floor at low duty. Measure stopping distance (A6/A15).

## Telemetry

Build with WiFi/MQTT: copy `config/wifi_secrets.example.h` to
`config/wifi_secrets.h` (gitignored), fill it in, then
`bash tools/vscode/build.sh NET=lwip MQTT=1`.

Topic `robot/IS01/telemetry` (5 Hz):

| Field | Meaning |
|---|---|
| `seq`, `t` | sequence number, ms since boot (gaps = drops) |
| `mode` | 0 init, 1 disarmed, 2 following, 3 line wait, 4 obstacle hold, 5 fault stop |
| `fault` | bits: 1 network, 2 motor, 4 line, 8 terrain, 16 range, 32 system |
| `stop` | shared stop requests (same bits); sensor bits withdraw on healthy publication, but mode stays FAULT_STOP during the controller's recovery dwell |
| `line` | `st` 0 init/1 found/2 lost/3 ambiguous/4 fault, `err`, `age` ms |
| `range` | `cm` (0 bad, 511 none), `st` 0 init/1 clear/2 blocked/3 fault, `age` |
| `duty` | commanded left/right % (not measured speed) |
| `odo` | `valid` is 0 until encoders exist |
| `hump` | terrain state, flags, pitch (0.01°), height/peak/max mm |
| `ctl` | max motor-loop gap ms, missed deadlines (A2/A6 evidence) |

Events on `robot/IS01/event` (mode changes). The heartbeat topic is kept.

## Tests

* `bash tools/test_robot.sh` — host: start/stop and sensor recovery policy,
  real RobotState stop-flag integration, ultrasonic capture, line classifier,
  telemetry buffer bound, terrain algorithm. (VS Code: *Test Robot (host)*.)
* `TEST=1` on target: S1-T01..03, S2-M01..03, S3-L01..02, S4-U03..04,
  S5-U01..11. Record results in `testing/*/TEST_LOG.md`.
* Nothing has been run on the robot yet — all hardware rows remain open.
