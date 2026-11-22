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
| FR1 autonomous, no remote navigation | ✅ The robot only publishes telemetry and subscribes to nothing. Barcodes are decoded on the robot; the dashboard is display-only. |
| FR2 line following | ✅ ADC targets 2 ms (GP26/27 steering, GP28 barcode), motor/P-steering control at 10 ms. Slow profile: 12% cruise, 24–26% sharp outer. **Speed is duty %, not cm/s** (no encoders). |
| FR3/FR4 barcode + turns | GP28 decodes single-character Code 39 route markers. A mapped scan is used once at the next marked junction. See [setup and testing](#barcode-junction-instructions). |
| FR5/FR6 hump detect/height | ⚠️ IMU-only front-ball rise/return: no motor commands/status, encoder, speed or distance inputs. Preset rest=1.90°, 10 mm=9.60°, 23 mm=16.34° with continuous calibrated interpolation. IMU debug off; one Serial `RAMP: detected; max height=...` result on each valid return to level. Short acceleration outliers yield flagged estimates; hard faults recover after 1 s healthy/level even while driving. Confirm heights after flashing. See [calibration](../app_program/subsystem4/README.md). |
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

GP26/GP27 straddle the tape; GP28 is barcode-only. Before applying a new
steering correction, the robot holds its heading for up to
`ROBOT_IR_JUNCTION_OBSERVE_MS` (150 ms), even on a weak edge and with no
queued instruction. If that weak graze uses up the window before the first
sensor actually reaches black, `ROBOT_IR_FIRST_BLACK_GRACE_MS` leaves at least
30 ms of straight driving from that first black hit. The windows overlap;
remaining on black or swapping sides does not keep extending the delay.
Confirmed junctions take priority on the next motor tick without waiting for
the grace to expire. Otherwise normal steering takes over.

The IR task checks whether both sensors reach `ROBOT_IR_JUNCTION_LEVEL`
(30% of each sensor's white-to-black span) together on two consecutive IR
samples (nominally 2 ms apart). Separate left/right hits and a single both-black
flash do not authorize junction entry. It retains a confirmed match for 40 ms so the motor loop can see it
between samples. Normal drive enters each junction by `ROBOT_ROUTE_ENTRY_MM`
(70 mm), then executes the queued instruction. With no instruction, it uses
`ROBOT_JUNCTION_DEFAULT(FORWARD)` in `config/barcode_routes.def` to drive
straight through. Change that row to `LEFT`, `RIGHT`, or `AROUND` (U-turn)
and rebuild to change the fallback. Queued instructions
still override it for one junction. Left/right pivot 90°; straight adds `ROBOT_ROUTE_EXIT_MM`
(30 mm) to the entry without pivoting. After success the robot resumes following.
Set `ROBOT_JUNCTION_STOP_ONLY=1` to restore the previous entry-and-hold behaviour.
Without valid wheel feedback the robot stops rather than guessing the distance.
The default build uses the stored GP26/GP27 white and black ADC values at
boot; no GP20 presses or serial session are needed. Start on the approach
with the line between the sensors. Tune `ROBOT_ROUTE_ENTRY_MM` to place the
wheel axle at the crossbar centre, accounting for coasting at the approach speed.

Left turns and U-turns (whether configured as the fallback or instructed) start
at 24% nominal pivot duty. A left turn scans at 18% from an estimated 55°
up to 125°. A U-turn starts looking for return tape at 115° on the nominal
encoder model, past the side arm. It sweeps at 16%, cuts pivot power on
return tape, and aborts at 188° if it misses.
These are encoder limits, not guarantees of chassis angle after coasting.
During the in-place U-turn only, valid ultrasonic pings are marked `PIVOT`:
side echoes do not trigger obstacle holds or servo scans, but sensor faults
and stale data still stop the robot. After the pivot the robot stays still
until fresh forward readings qualify as CLEAR. Entry, forward wiggles and
other turns retain normal obstacle protection. Keep the pivot footprint clear.
The IR task remembers the side and time of a tape edge between motor ticks.
During the leftward pivot, GP26 (left) normally crosses first. Instead of
braking at first contact, the robot sweeps until the tape clears a sensor or
GP27 (right) sees it. Blank floor without a recent edge does not qualify.
On that IR reference the U-turn cuts pivot power immediately. Only a 90°
left turn continues for an estimated 4° at 15% duty (`ROBOT_LEFT_OVERSHOOT_MDEG`),
capped by the existing search angle and timeout. Both settle without reverse trim. In normal drive the robot
makes a short forward wiggle without first needing a centred reading:
right arc (left wheel up to 16 mm), then left arc (right wheel up to 32 mm),
with the inner wheel unpowered. The first live one-sided black reading with a
steering error hands control directly to the follower, without its usual 150 ms
observation delay. Blank floor is not success: if neither arc finds tape, or
1.8 s elapses across both legs, the robot stops. Tune `ROBOT_UTURN_WIGGLE_MM`,
`ROBOT_UTURN_WIGGLE_DUTY` and `ROBOT_UTURN_WIGGLE_MS` in `robot_config.h`.
The one-shot IR test still ends at rest without the wiggle. If either wheel reaches its search limit without seeing tape, the
turn times out, or sensor/obstacle protection interrupts it, the robot stops
rather than following blindly. Tune `ROBOT_UTURN_ALIGN_START_MDEG`,
`ROBOT_UTURN_ALIGN_LIMIT_MDEG` and `ROBOT_UTURN_ALIGN_DUTY` in `robot_config.h`.

Right turns use the same 55°–125° IR search window as left turns, but **cut
pivot power on the first fresh one-sided edge**. A recent flash during this
sweep also counts if the tape passed between motor ticks. There is no extra
powered overshoot. After settling, normal drive arcs left first (right wheel up
to 16 mm), then right (left wheel up to 32 mm), with the same live-edge handoff
and shared timeout as the leftward pivots.

Two sensors cannot distinguish a crossroads from every wide bend or infer
which exits exist. Use a marker wide enough to cover both GP26 and GP27 at
once, and a real branch in the test direction.

### First junction only (no barcode or dashboard)

The one-shot IR turn test is separate from normal route following.
Run `make -C build_make IR_JUNCTION=around -j8` to produce `*_ir_around.uf2`.
It follows the line to the first junction, drives the axle onto it, pivots
180°, and stops until reset. `IR_JUNCTION=left` or `right` builds a 90° test
instead. Barcode instructions, MQTT commands, automatic obstacle
bypass, and automatic fault reboot are not part of this test. Verify the
`S5_BENCH` ultrasonic pins and `ROBOT_ROUTE_ENTRY_MM` before flashing, and
start on a clear approach, not on the junction. If the status reaches
**Moving onto the junction** but the axle passes the pivot point before the
turn, measure the travel needed from detection to the junction centre and
adjust `ROBOT_ROUTE_ENTRY_MM`, not the detection delay.

The U-turn image calibrates to your track at boot. With the motors off, put
GP26/GP27 at their running height over the white floor and press GP20. Keep
still for a second, then repeat over a black sample wide enough to cover both
sensors. Position the robot on a clear approach (tape between the sensors),
then press GP20 a third time to allow normal startup checks and drive.
If the robot still goes straight, capture USB serial `IR:` and `JUNCTION:`
lines. `JUNCTION: DETECTED: ENTER` confirms detection; `TURNING` confirms
it reached the pivot stage. Without either, check that the crossbar covers
both sensor paths and compare the ADC readings with the calibration values.

## Bring-up checklist (do in order)

1. **Board audit (A17):** open the GP28 battery-sense link; Echo through the
   10 k/15 k divider (measure ≤3.3 V); HC-SR04 on verified 5 V; common GND.
2. **Accelerometer:** I2C1 SDA=GP2, SCL=GP3. The driver checks `WHO_AM_I = 0x49`
   at 0x1d/0x1e (LSM303D), or 0x33 at 0x19/0x18 (DLHC/LIS3DH-compatible).
   The report's GY-511/LSM303DLHC uses **0x19 for acceleration**, not its 0x1e
   magnetometer. Raw debug prints probe results/errors and idle pin levels;
   unknown identities are not programmed. See [IMU troubleshooting](../app_program/subsystem4/README.md).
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
| `hump` | terrain state, flags (1=height valid, 2=simulated, 4=done, 8=tilt valid, 16=motion-skipped estimate), pitch (0.01°), height/peak/max mm; optional `TERRAIN_SERIAL_DEBUG=1` prints retained peak tilt (off by default) |
| `ctl` | max motor-loop gap ms, missed deadlines (A2/A6 evidence) |

Events on `robot/IS01/event` (mode changes). The heartbeat topic is kept.

### Compact console logging

Normal console output is intentionally sparse: NAV prints a compact line on
mode/fault/stop changes (polled once a second), or every five seconds while
stable. Routine ultrasonic readings and MQTT heartbeat TX confirmations are
not printed. Ultrasonic timing summaries run every 30 seconds; changed errors,
state transitions, startup/calibration warnings and barcode results remain.
The 5 Hz MQTT status publication and heartbeat messages themselves are unchanged.
These source-level reductions also reduce traffic on the mirrored log topic.

### Serial output over MQTT

MQTT-enabled builds also mirror T-Monitor serial output (`tm_printf`,
`tm_putstring`, etc.) to **`robot/IS01/log`**. Serial text output is enabled
by default (`SERIAL_OUTPUT=1`), alongside MQTT. The default USB CDC console
can be viewed in a serial monitor at 115200 baud; UART output still depends
on the console/crash-report build settings. To mute serial but keep MQTT:

```bash
bash tools/vscode/build.sh NET=lwip MQTT=1 SERIAL_OUTPUT=0
```

With serial muted and MQTT disabled/unavailable, there is no live text output.
Restore serial for diagnosing WiFi/broker startup problems. This switch controls
T-Monitor output, not direct SDK or raw hardware UART writes.
In MQTT Explorer, expand `robot` → `IS01` → `log` and open its message history;
this topic contains plain text, not the status JSON. Messages are chunks of
up to 256 bytes, so a line may span messages or a message may contain several
lines. Concatenate payloads in arrival order for a serial-like stream.

The console only appends to a static 4096-byte queue, including early boot
output; all MQTT calls remain on the WiFi task. Up to two chunks are attempted
per 200 ms telemetry tick, after status/events. Logs use QoS 0 and are not
retained: subscribe before boot to see the queued startup messages. A full
queue drops new bytes, and lock contention can drop a console fragment;
network stalls never block console producers. Chunks stay queued when the
MQTT output buffer is busy. This is a best-effort diagnostic mirror, not a lossless
flight recorder. Direct SDK `printf`/hardware UART writes bypassing T-Monitor
are not captured. UART-only/panic operation without a functioning WiFi task
cannot deliver live MQTT logs. Avoid printing secrets on serial: they will
also be visible to broker subscribers.

Build and flash with `bash tools/vscode/build.sh NET=lwip MQTT=1` as above.

## Barcode junction instructions

Edit [`config/barcode_routes.def`](../config/barcode_routes.def). The default
map is `D` → U-turn, `X` → left, `Y` → right, `Z` → straight. To check decoding
without telemetry, run a junction with no card (straight), then repeat with the
D card before the junction (U-turn). A later junction with no new card should
again be straight. `Z` is indistinguishable from no read by motion alone.
Use a single Code 39 letter (`A–Z`) supported by the on-board decoder. For example:

```c
ROBOT_BARCODE_ROUTE('A', RIGHT)
```

Rebuild with `make -C build_make -j8` after editing; refresh the dashboard to
preview the same file. Before flashing the resulting
`build_make/mtk3pico_smp1_usb_cdc_wifi_lwip_mqtt.uf2`, verify the ultrasonic
pin profile in `app_program/subsystem5/s5_config.h`: `S5_BENCH=1` uses GP0/GP1,
whereas the team robot's GP6/GP7 wiring requires `S5_BENCH=0` and a rebuild.
Route execution does not need Wi-Fi or MQTT. See the
[dashboard test card](../tools/dashboard/README.md#barcode-instruction-cards).

GP28 must read a complete single-character frame (e.g. `*D*`, without a
checksum), in either direction, with a white margin of at least 3 narrow widths
before and after. The on-robot decoder (`app_program/subsystem3/barcode_decode.h`)
uses wheel distance instead of wall time so short pauses don't stretch bars.
Keep GP28 calibrated and its barcode below the sensor at the right height.
Confirmed scans also log `BARCODE: *D* read forward, ...` on USB serial and are
published on `robot/IS01/barcode/decoder` for the dashboard to display. Nothing
on the dashboard can trigger or change an instruction.

The first mapped scan waits for the next new junction (both GP26 and GP27 on
black); a single-sensor edge is not a junction. A scan completed on the
detection tick can select that junction. Later scans during entry or turning
cannot change the committed action and are ignored. The robot drives onto
the crossing before a 90° turn, 180° U-turn, or straight exit, and uses the
instruction once. Place the barcode and its entire quiet margin before the
junction, in GP28's path only. Allow enough space to turn on the selected
branch: both steering sensors seeing white cannot distinguish a centred line
from an absent one.

Measure `ROBOT_ROUTE_ENTRY_MM` in `app_program/robot_config.h` from the GP26/27
sensing line to the wheel axle (70 mm is an initial value), and verify pivot
angles on a clear test track before normal use. Routes require valid encoders
and the ultrasonic stop checks. An obstacle or fault cancels a pending route;
if it interrupts entry or a turn, the route aborts and does not resume. A route
abort holds the robot stopped; inspect it before resetting. For host tests,
run `bash tools/test_robot.sh`.

## Tests

* `bash tools/test_robot.sh` — host: start/stop and sensor recovery policy,
  real RobotState stop-flag integration, ultrasonic capture, line classifier,
  telemetry buffer bound, terrain algorithm. (VS Code: *Test Robot (host)*.)
* `TEST=1` on target: S1-T01..03, S2-M01..03, S3-L01..02, S4-U03..04,
  S5-U01..11. Record results in `testing/*/TEST_LOG.md`.
* Nothing has been run on the robot yet — all hardware rows remain open.
