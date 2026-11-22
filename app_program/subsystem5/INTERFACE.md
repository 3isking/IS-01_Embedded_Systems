# Subsystem 5 — Obstacle Detection: interface

Owner: Buddy 5 (2500338). Code: `app_program/subsystem5/`. Only subsystem 5 writes these objects.
Pins and tunable settings: `app_program/subsystem5/s5_config.h`.
Include `"../subsystem5/subsystem5.h"` to use them.

## Temporary test bypass

`ROBOT_ULTRASONIC_STOP_ENABLE` is currently **0** in `../robot_config.h`.
The sensor still measures/publishes/logs its actual state, but its BLOCKED,
FAULT, INIT and stale data do **not** inhibit robot motion or startup.
Line, motor/watchdog and system stops remain active. Restore **1** and
rebuild/flash to re-enable obstacle protection; the normal motion rules below
apply only with that switch enabled.

Servo testing is also paused: `S5_USE_SCAN = 0`, `S5_SCAN_STARTUP = 0`.
The task holds the configured servo signal GP17 LOW using SIO (no servo PWM),
without disabling the shared PWM peripheral or changing motor settings.
This removes software pulse commands, not servo power. If it still thrashes,
power off and disconnect the servo, then check actual signal wiring and the
servo supply/common ground. Do not reconnect until the cause is isolated.

## Integrated robot (branch RobotIntegration)

- Current wiring selection is preserved: **GP0 Trig / GP1 Echo**, servo GP17 (`S5_BENCH = 1` in `s5_config.h`). The report's alternative map is GP6/GP7, servo GP15; do not change the selection without checking physical wiring. Echo must be level-shifted to ≤3.3 V.
- Every published reading also goes to RobotState (`robot_publish_range`). After launch,
  BLOCKED pauses motion and may resume after CLEAR. FAULT or stale CLEAR data
  (older than `ROBOT_RANGE_MAX_AGE_MS`, currently 350 ms) enters FAULT_STOP.
  Sensor-only FAULT_STOP automatically recovers after 1000 ms of continuously
  fresh, healthy line + CLEAR range, with at least 3 distinct range updates.
  A malformed pulse faults immediately; ordinary missing echoes hold the last
  state until the timeout. Neither is ever treated as clear.
- Beep disabled (`S5_BEEP 0` in `s5_config.h`): the report baseline has no buzzer.
- Servo scan, width/clearance estimate (FR8), side decision (`obstacle_decision.h`) and the bypass manoeuvre with line reacquisition (FR9-FR10, `../subsystem2/obstacle_bypass.h`, `ROBOT_BYPASS_ENABLE` in `../robot_config.h`) are implemented. Scans run on BLOCKED after Motor Control's zero-duty acknowledgement (`S5_SCAN_ON_BLOCK = 1`); startup scanning is off.

## What subsystem 5 provides

### IF-S5-01 `flg_obstacle` — event flag (stop decision)

Exactly one bit is set once the first decision is made (no bit = not decided yet, treat as **not clear**).

| Bit | Value | Meaning | What the user should do |
|---|---|---|---|
| `S5_FLG_CLEAR` | 0x0001 | Valid readings show the path clear | May move |
| `S5_FLG_BLOCKED` | 0x0002 | Valid object at ≤ `S5_STOP_CM` | Stop |
| `S5_FLG_FAULT` | 0x0004 | No valid reading for `S5_FAULT_MS` (300 ms) | Stop (FR12: invalid sensor data inhibits motion) |
| `S5_FLG_STOP` | 0x0006 | Mask: BLOCKED or FAULT | Stop if any bit set |

Rules for users: wait with `tk_wai_flg(flg_obstacle, ..., TWF_ORW, ...)` or poll with `tk_ref_flg`.
**Never clear it** (no `TWF_CLR`/`TWF_BITCLR`, no `tk_clr_flg`); it holds a state, not a one-shot event.

### IF-S5-02 `s5_get_range(S5_RANGE *out)` — latest reading

Copies under S5's mutex (`TA_INHERIT`, 5 ms bounded wait). Returns `E_OK`, `E_PAR` (NULL) or a timeout error.

| Field | Type | Meaning |
|---|---|---|
| `dist_cm` | UH (9 bits used) | cm, median of the last 3 valid readings, 1–510. **0 = bad reading**, **511 = nothing in range** (Tribunal 1, CR1) |
| `state` | UB | `S5_ST_INIT` 0, `CLEAR` 1, `BLOCKED` 2, `FAULT` 3, `PIVOT` 4 (off-axis U-turn ping; IF-S5-01 reports BLOCKED, not clearance) |
| `err` | UB | reason for the last reading: 0 ok, 1 no echo, 2 echo stuck high, 3 out of range, 4 timer, 5 ambiguous echo/glitch |
| `echo_us` | UW | raw echo time in µs (0 if none) — kept 32-bit, Tribunal 1 |
| `t_ms` | UW | `tk_get_tim()` low word when measured; age = now − `t_ms` |

Update rate: one reading per 70 ms (`S5_US_PERIOD_MS`). `s5_range_age_ms(&r)` gives the age; reject data older than about 300 ms.

### IF-S5-03 `s5_get_scan(S5_SCAN *out)` — last obstacle scan (FR8)

Defined in `scan.h`. Copies the last completed servo scan. Returns `E_OBJ` until the first scan.

| Field | Meaning |
|---|---|
| `valid` | 0 = do not use (too many bad readings, or nothing in the car's path) |
| `closest_cm`, `closest_deg` | location of the obstacle |
| `width_cm` | beam-corrected width plus margin (errs wider) |
| `clear_left_cm`, `clear_right_cm` | free sideways space beside the obstacle |
| `side` | `S5_SIDE_LEFT` 1, `S5_SIDE_RIGHT` 2, `S5_SIDE_NONE` 0 = blocked, stay stopped |
| `why` | reason for `side`, `OBS_WHY_xxx` in `obstacle_decision.h` (see below) |
| `shift_cm` | sideways move the car centre needs to pass with FR9 clearance (0 if NONE) |
| `t_ms`, `duration_ms` | when it finished, how long it took (~3–4 s) |

### Side decision (FR9, decision only, `obstacle_decision.h`)

After every scan, `us_task` decides which way around the obstacle to go. The motor task acts on
a fresh LEFT/RIGHT decision (see "Bypass" below); NONE keeps the car in `OBSTACLE_HOLD`.
A side with no return inside the corridor counts as **open**: space past the ±40° sweep is not
proven empty, but the bypass only drives into it with the forward ultrasonic active.
Rules, in order. Staying put is a last resort; every forward bypass leg is guarded by the forward ultrasonic:

| # | Condition | `side` | `why` |
|---|---|---|---|
| 1 | scan invalid (< `S5_SCAN_MIN_GOOD_PCT` = 50% good points; 2 pings per angle) | NONE, rescan | 4 invalid scan |
| 1 | nothing within `S5_SCAN_OBJ_MAX_CM` in the path | NONE, rescan | 5 no object in path |
| 1 | object runs past **both** sweep edges (one edge = that side blocked, width is a lower bound) | sweep end reading farther (tie: default) | 10 wide object, best guess |
| 2 | neither gap ≥ car + 2 × `S5_BYPASS_CLEAR_CM`, but one ≥ car + 2 × 1 cm | wider such gap, car centred in it | 9 tight gap, last resort |
| 2 | neither gap ≥ car + 2 cm (a wall actually seen) | NONE, rescan | 7 no gap fits the car |
| 3 | exactly one gap fits | that side | 0 only side with room |
| 4 | both fit: smaller sideways shift (shorter detour, FR10) | LEFT/RIGHT | 1 shorter detour |
| 4 | both fit, shifts within `OBS_TIE_CM` (3 cm): wider gap | LEFT/RIGHT | 2 more room |
| 4 | full tie | `OBS_DEFAULT_SIDE` (RIGHT) | 3 tie, default side |

Published to: serial (`DECISION: obstacle #n -> LEFT (shorter detour) ...`), RobotState
(`RobotSnapshot.obstacle`, `robot_publish_obstacle`, with no stop or fault effect) and telemetry events
`{"src":"ultra","evt":"side","v":side}` / `{"evt":"why","v":why}`. The status JSON has no room left
(507/512 bytes worst case). Host tests: `testing/subsystem5/test_obstacle_decision.c` (S5-D01..D12).

### Bypass (motor task, `subsystem2/obstacle_bypass.h`)

Pivot 45° toward the side, drive out `shift_cm / sin 45°`, pivot back parallel, drive past
(obstacle distance + width + ultrasonic-to-axle + 30 mm: the axle, not the rear, must clear it), pivot 45° back toward the line, drive until a
steering sensor sees black (max planned return + 200 mm), drive on by the sensor-to-axle distance
(`ROBOT_BYPASS_SENSOR_TO_AXLE_MM`) so the wheels are over the line, then pivot back watching the IR
sensors and hand over to line following the moment a sensor reaches the tape; the follower steers
at once (no straight junction-observe pause). Pivot limit 45° + 30°, then hand over anyway.
Distances come from encoder counts (needs `ROBOT_ENCODER_FEEDBACK_ENABLE 1`).

- Forward legs need fresh CLEAR range. BLOCKED pauses (progress kept); 2 s blocked aborts.
- Pivots turn in place and ignore BLOCKED (the obstacle is beside the car).
- Range fault/stale, any latched stop, invalid encoder, wrong-direction wheel, 6 s phase timeout
  or no line found: abort to zero duty, normal control takes over.
- While a bypass runs, `us_task` does not scan; if BLOCKED when it ends, it rescans once.
  Three consecutive failed bypasses: stay stopped.
- Serial: `BYPASS: <phase> side=LEFT out=.. mm pass=.. mm attempt=n` per phase, `reason=` on abort.
  Robot mode `BYPASSING` (6). Tests: `testing/subsystem2/test_obstacle_bypass.c`, `BYPASS_LEFT` in
  `test_motor_encoder_bypass.c`.

During a scan `flg_obstacle` stays BLOCKED and the range data is not refreshed (its age grows), so a reader that checks the age treats it as stale.

### Decision rules

- Filtered (median of 3) distance ≤ `S5_STOP_CM` (25 cm) → BLOCKED, then scan. Worst case object-to-stop-command ≈ 2 × 70 ms + measurement + Motor Control's 10 ms ≈ 155 ms, inside the Tribunal 1 limit of 200 ms (checked by test S5-U12 and printed every 5 s).
- CLEAR needs 3 readings in a row > `S5_CLEAR_CM` (30 cm) (or nothing in range).
- Still BLOCKED `S5_SCAN_RESCAN_MS` (1.5 s) after a NONE decision: rescan, up to `S5_SCAN_RESCAN_MAX` (3) times per blocked episode.
- Bad readings never create CLEAR; ordinary missing echoes for 300 ms → FAULT.
- Coalesced, repeated or out-of-order Echo edges and pulses below the sensor's 2 cm minimum are bad captures (`US_ERR_GLITCH`), not distances. They cause immediate FAULT so a genuinely too-close target cannot be hidden by the previous CLEAR sample. They never authorize motion; valid 2–30 cm echoes still block normally.
- After FAULT, both median count and write index reset so recovery cannot reuse old close readings.
- `S5_STOP_CM` = 30 is a placeholder from FR7; final value from A15 (speed × latency + braking distance).

## What subsystem 5 needs from others (to agree, not implemented here)

| From | Need | Why |
|---|---|---|
| Motor Control (Buddy 2) | Read `flg_obstacle` in the 10 ms loop and brake on `S5_FLG_STOP`, **or** give S5 a STOP request object/bit to set | Obstacle stop has top priority (Tribunal 1, 23:08) |
| Motor Control (Buddy 2) | Stopped acknowledgement | Scan only after the car has stopped (Section 6.3) |
| Motor Control (Buddy 2) | Measured ultrasonic-to-axle / IR-to-axle distances for `ROBOT_BYPASS_US_TO_AXLE_MM`, `ROBOT_BYPASS_SENSOR_TO_AXLE_MM`, `S5_CAR_WIDTH_CM` | Bypass leg lengths (FR9) |
| Line Following (Buddy 3) | Line-found event | Reacquire line within 50 cm (FR10) — later |
| Telemetry (Buddy 1) | Which S5 fields go into RobotState (proposal: `dist_cm`, `state`) | FR11 telemetry |
| Team | Fault-byte bit number for S5 (proposal: FAULT state sets it) | Shared fault byte (Tribunal 1, 20:29) |

## Diagnosing false short readings on the robot

- Use the root project's robot build, not the separate `embproject/` copy. Confirm the boot line matches your actual wiring (currently `Trig=GP0 Echo=GP1` with `S5_BENCH = 1`); Echo must use the voltage divider.
- State-change and periodic logs include captured trigger-to-rise delay and Echo width. `ambiguous echo edges / sub-minimum pulse` indicates a rejected capture and immediate safe stop. A large or changing rise delay can suggest IRQ timing trouble, but only a scope/logic analyser can distinguish actual Echo timing from delayed software timestamps.
- **Automatic motion can resume after sensor recovery.** A blocked path, stale data, new bad echo, unhealthy line, disabled drive or a control-loop scheduling gap restarts the recovery dwell. Motor/watchdog, system and optional terrain hard stops still require local reset.
- Compare a stationary run with a secured wheels-off-ground motor run, keeping the sensor view unchanged. Errors only with motors running suggest supply/ground noise or vibration, but do not prove the cause. Power off before disconnecting motors or the servo for isolation tests.
- Check sensor supply/GND, short secure Echo wiring away from motor leads, and whether the beam sees the chassis or floor. Never suppress all 1–30 cm readings: that would hide real obstacles.
- Host capture regressions run with `bash tools/test_robot.sh`; real robot validation and scope/logic-analyser measurements are still required.

## Integration tests (run with the partner)

| ID | With | Steps | Pass |
|---|---|---|---|
| INT-S5-01 | Buddy 2 | Drive forward at 15–20 cm/s toward a box | Car stops with ≥ 5 cm gap; serial shows `CLEAR -> BLOCKED` |
| INT-S5-02 | Buddy 2 | Unplug the sensor's Echo wire while driving | `-> FAULT` within 300 ms and car stops |
| INT-S5-03 | Buddy 1 | Telemetry running, move a box 10–100 cm | Dashboard distance matches serial within one 200 ms frame |

## Open items for the team

- Priority: S5 now uses 16–17 (Week 6 rank P3, after Motor P1 and Line P2). Proposed bands for `TEAM.md` section 4, by Week 6 rank: Motor 12–13, Line 14–15, Obstacle 16–17, Terrain 18, Barcode 19, WiFi 20–21 (template defaults differ — team to agree).
- Pins: bench uses Grove 1 (GP0 Trig / GP1 Echo); Week 6 table says GP6/GP7. All S5 pins and settings are in `s5_config.h` (section 1 lists both boards).
- **Scan trigger (needs Buddy 2):** on the bench the scan starts as soon as BLOCKED starts. On the car it must start only after Motor Control acknowledges "stopped" (Section 6.3); `S5_SCAN_ON_BLOCK` now defaults off on the robot; triggering from that acknowledgement remains to be implemented.
- **Servo pin / PWM:** Maker Pi Pico bench GP16 (ESP-01 socket, slice 0A); Robo Pico GP15 (slice 7B, Week 6). Neither shares a slice with the motors (4, 5).
- **GPIO interrupt (needs agreement):** S5 captures Echo with the GPIO edge interrupt IO_IRQ_BANK0 (interrupt 13). All GPIO pins share this one interrupt and only one handler can be registered. If Motor Control's encoders also use GPIO interrupts (rather than PIO), the team needs one shared dispatcher. Until then S5 can switch to polling with `S5_ECHO_IRQ 0`.
- Kernel objects used by S5: 2 tasks (us_task 16, beep_task 17), 3 event flags (obstacle, Eecho, beep), 1 mutex, 1 interrupt handler (13), PWM slices 0 (servo, bench) and 1 (buzzer). Without `beep.c`: 1 task, 2 flags.
- Buzzer (optional, `beep.c`): GP18 on the Maker Pi Pico. It releases the PWM block from reset (only releases, never resets it), which Motor Control's PWM also needs.
