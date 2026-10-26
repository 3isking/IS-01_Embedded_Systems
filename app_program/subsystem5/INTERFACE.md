# Subsystem 5 — Obstacle Detection: interface

Owner: Buddy 5 (2500338). Code: `app_program/subsystem5/`. Only subsystem 5 writes these objects.
Pins and tunable settings: `app_program/subsystem5/s5_config.h`.
Include `"../subsystem5/subsystem5.h"` to use them.

## Integrated robot (branch RobotIntegration)

- Pins: Robo Pico **GP6 Trig / GP7 Echo**, servo GP15 (`s5_config.h` section 1, checked against `robot_config.h`); Echo via the 10k/15k divider.
- Every published reading also goes to RobotState (`robot_publish_range`). After launch,
  BLOCKED, FAULT, or range data older than 250 ms (a run of bad echoes) latches a stop
  in Motor Control until local reset. A single bad echo is held, never treated as clear.
- Beep disabled (`S5_BEEP 0` in `s5_config.h`): the report baseline has no buzzer.
- Servo scan and width/clearance estimate (FR8) are implemented (`scan.c`, IF-S5-03) and run while BLOCKED. During a scan the range data is not refreshed, so Motor Control's 250 ms age check keeps the car stopped. Bypass motion and line reacquisition (FR9-FR10) are **not implemented** (they need Motor Control's motion interface).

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
| `state` | UB | `S5_ST_INIT` 0, `CLEAR` 1, `BLOCKED` 2, `FAULT` 3 |
| `err` | UB | reason for the last reading: 0 ok, 1 no echo, 2 echo stuck high, 3 out of range, 4 timer |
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
| `t_ms`, `duration_ms` | when it finished, how long it took (~3–4 s) |

During a scan `flg_obstacle` stays BLOCKED and the range data is not refreshed (its age grows), so a reader that checks the age treats it as stale.

### Decision rules

- Filtered (median of 3) distance ≤ 30 cm → BLOCKED. Worst case object-to-stop-command ≈ 2 × 70 ms + measurement + Motor Control's 10 ms ≈ 155 ms, inside the Tribunal 1 limit of 200 ms (checked by test S5-U12 and printed every 5 s).
- CLEAR needs 3 readings in a row > 35 cm (or nothing in range).
- Bad readings never create CLEAR; a run of them for 300 ms → FAULT.
- `S5_STOP_CM` = 30 is a placeholder from FR7; final value from A15 (speed × latency + braking distance).

## What subsystem 5 needs from others (to agree, not implemented here)

| From | Need | Why |
|---|---|---|
| Motor Control (Buddy 2) | Read `flg_obstacle` in the 10 ms loop and brake on `S5_FLG_STOP`, **or** give S5 a STOP request object/bit to set | Obstacle stop has top priority (Tribunal 1, 23:08) |
| Motor Control (Buddy 2) | Stopped acknowledgement | Scan only after the car has stopped (Section 6.3) |
| Motor Control (Buddy 2) | Bypass motion request format (command code + source ID) | Bypass manoeuvre (FR9) — later |
| Line Following (Buddy 3) | Line-found event | Reacquire line within 50 cm (FR10) — later |
| Telemetry (Buddy 1) | Which S5 fields go into RobotState (proposal: `dist_cm`, `state`) | FR11 telemetry |
| Team | Fault-byte bit number for S5 (proposal: FAULT state sets it) | Shared fault byte (Tribunal 1, 20:29) |

## Integration tests (run with the partner)

| ID | With | Steps | Pass |
|---|---|---|---|
| INT-S5-01 | Buddy 2 | Drive forward at 15–20 cm/s toward a box | Car stops with ≥ 5 cm gap; serial shows `CLEAR -> BLOCKED` |
| INT-S5-02 | Buddy 2 | Unplug the sensor's Echo wire while driving | `-> FAULT` within 300 ms and car stops |
| INT-S5-03 | Buddy 1 | Telemetry running, move a box 10–100 cm | Dashboard distance matches serial within one 200 ms frame |

## Open items for the team

- Priority: S5 now uses 16–17 (Week 6 rank P3, after Motor P1 and Line P2). Proposed bands for `TEAM.md` section 4, by Week 6 rank: Motor 12–13, Line 14–15, Obstacle 16–17, Terrain 18, Barcode 19, WiFi 20–21 (template defaults differ — team to agree).
- Pins: bench uses Grove 1 (GP0 Trig / GP1 Echo); Week 6 table says GP6/GP7. All S5 pins and settings are in `s5_config.h` (section 1 lists both boards).
- **Scan trigger (needs Buddy 2):** on the bench the scan starts as soon as BLOCKED starts. On the car it must start only after Motor Control acknowledges "stopped" (Section 6.3); switch `S5_SCAN_ON_BLOCK` off and trigger it from that acknowledgement.
- **Servo pin / PWM:** Maker Pi Pico bench GP16 (ESP-01 socket, slice 0A); Robo Pico GP15 (slice 7B, Week 6). Neither shares a slice with the motors (4, 5).
- **GPIO interrupt (needs agreement):** S5 captures Echo with the GPIO edge interrupt IO_IRQ_BANK0 (interrupt 13). All GPIO pins share this one interrupt and only one handler can be registered. If Motor Control's encoders also use GPIO interrupts (rather than PIO), the team needs one shared dispatcher. Until then S5 can switch to polling with `S5_ECHO_IRQ 0`.
- Kernel objects used by S5: 2 tasks (us_task 16, beep_task 17), 3 event flags (obstacle, Eecho, beep), 1 mutex, 1 interrupt handler (13), PWM slices 0 (servo, bench) and 1 (buzzer). Without `beep.c`: 1 task, 2 flags.
- Buzzer (optional, `beep.c`): GP18 on the Maker Pi Pico. It releases the PWM block from reset (only releases, never resets it), which Motor Control's PWM also needs.
