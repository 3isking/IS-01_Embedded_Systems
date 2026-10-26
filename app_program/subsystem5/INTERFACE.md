# Subsystem 5 — Obstacle Detection: interface

Owner: Buddy 5 (2500338). Code: `app_program/subsystem5/`. Only subsystem 5 writes these objects.
Include `"../subsystem5/subsystem5.h"` to use them.

## Integrated robot (branch RobotIntegration)

- Pins: Robo Pico **GP6 Trig / GP7 Echo** (`S5_BOARD_MAKER_PI_PICO 0`); Echo via the 10k/15k divider.
- Every published reading also goes to RobotState (`robot_publish_range`). After launch,
  BLOCKED, FAULT, or range data older than 250 ms (a run of bad echoes) latches a stop
  in Motor Control until local reset. A single bad echo is held, never treated as clear.
- Beep disabled (`S5_BEEP 0`): the report baseline has no buzzer.
- Servo scan, width estimate and bypass (FR8-FR10) are **not implemented**.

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

Update rate: one reading per 100 ms (`S5_US_PERIOD_MS`). `s5_range_age_ms(&r)` gives the age; reject data older than about 300 ms.

### Decision rules

- Filtered (median of 3) distance ≤ 30 cm → BLOCKED immediately (worst case 2 pings = 200 ms after the object appears).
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
- Pins: bench uses Grove 1 (GP0 Trig / GP1 Echo); Week 6 table says GP6/GP7 — one `#define` each in `subsystem5.h`.
- Kernel objects used by S5: 2 tasks (us_task 16, beep_task 17), 2 event flags, 1 mutex. Without `beep.c`: 1 task, 1 flag, 1 mutex.
- Buzzer (optional, `beep.c`): GP18 on the Maker Pi Pico. It releases the PWM block from reset (only releases, never resets it), which Motor Control's PWM also needs.
