# RoboCar integration guide

Branch `RobotIntegration`. Source of truth for wiring: the Week 6 report,
section 2 (Robo Pico pin map). Decisions follow Tribunal 1 (CR1 compact data,
obstacle stop top priority, telemetry lowest priority and outbound only).

## What is integrated

| Requirement | Status in this firmware |
|---|---|
| FR1 autonomous, no remote navigation | ✅ MQTT is publish-only (subscription removed). No input changes motion. |
| FR2 line following | ✅ 3-sensor ADC (GP26–28), calibrated, P-steering at 10 ms. **Speed is duty %, not cm/s** (no encoders). |
| FR3/FR4 barcode + turns | ❌ Not implemented: barcode grammar/finish pattern not agreed (A8/A9). Junctions/all-black → **stop**, never guessed. |
| FR5/FR6 hump detect/height | ⚠️ Terrain task runs and publishes, but height stays **invalid** until encoder odometry exists. |
| FR7 obstacle ≥30 cm | ✅ HC-SR04 (GP6/GP7), median filter, BLOCKED ≤30 cm → latched stop. |
| FR8–FR10 scan, bypass, reacquire | ❌ Not implemented (no servo driver, no encoders). Obstacle = **stop and hold until reset**. |
| FR11 telemetry ≥5 Hz | ✅ 200 ms status JSON + event queue (needs `NET=lwip MQTT=1`). |
| FR12 stop paths | ✅ Stop flag + wakeup, latched; stale line (>60 ms) or range (>250 ms), line lost >300 ms, ambiguous line, sensor fault, control-loop overrun (>30 ms) → stop. Timed PWM commands (30 ms) expire if the motor task stalls. |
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
* With drive enabled, the robot launches only after 2 s of continuously
  healthy line (centre on line) **and** CLEAR range. After launch any
  latched stop needs a **local reset** (no automatic resume).
* Duties are bring-up guesses (base 25 %, steer ±15 %). Tune on lifted wheels.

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
| `stop` | latched stop causes (same bits) |
| `line` | `st` 0 init/1 found/2 lost/3 ambiguous/4 fault, `err`, `age` ms |
| `range` | `cm` (0 bad, 511 none), `st` 0 init/1 clear/2 blocked/3 fault, `age` |
| `duty` | commanded left/right % (not measured speed) |
| `odo` | `valid` is 0 until encoders exist |
| `hump` | terrain state, flags, pitch (0.01°), height/peak/max mm |
| `ctl` | max motor-loop gap ms, missed deadlines (A2/A6 evidence) |

Events on `robot/IS01/event` (mode changes). The heartbeat topic is kept.

## Tests

* `bash tools/test_robot.sh` — host: start/stop policy, line classifier,
  telemetry buffer bound, terrain algorithm. (VS Code: *Test Robot (host)*.)
* `TEST=1` on target: S1-T01..03, S2-M01..03, S3-L01..02, S4-U03..04,
  S5-U01..11. Record results in `testing/*/TEST_LOG.md`.
* Nothing has been run on the robot yet — all hardware rows remain open.
