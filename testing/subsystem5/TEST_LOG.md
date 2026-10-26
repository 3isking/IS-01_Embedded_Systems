# Subsystem 5 — test log

**Subsystem:** Obstacle Detection (HC-SR04)  ·  **Student ID:** 2500338  ·  **Code:** `app_program/subsystem5/`

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| S5-U01 | 1 µs hardware timer counts | A13 | auto | `make TEST=1`, flash `_test.uf2` | `[TEST] S5-U01 PASS` |
| S5-U02 | Sensor answers ≥ 8 of 10 pings | A13, FR7 | auto | Box 10–100 cm in front, flash `_test.uf2` | `[TEST] S5-U02 PASS` |
| S5-U03 | Latest distance plausible | A13 | auto | as S5-U02 | `[TEST] S5-U03 PASS` |
| S5-U04 | 9-bit code: 0 bad, 511 none, cm rounded, clamped | IF-S5-02, CR1 | auto | `subsystem5_test.c` | `[TEST] S5-U04 PASS` |
| S5-U05 | `s5_get_range` data younger than 300 ms | IF-S5-02 | auto | `subsystem5_test.c` | `[TEST] S5-U05 PASS` |
| S5-U06 | `s5_get_range(NULL)` returns `E_PAR` | IF-S5-02 | auto | `subsystem5_test.c` | `[TEST] S5-U06 PASS` |
| S5-U07 | One flag bit set, matches state | IF-S5-01 | auto | `subsystem5_test.c` | `[TEST] S5-U07 PASS` |
| S5-U08 | Valid reading ≤ 30 cm → BLOCKED | FR7, IF-S5-01 | auto | Box at 20 cm, flash `_test.uf2` | `[TEST] S5-U08 PASS` |
| S5-M01 | Accuracy at 10 / 30 / 100 cm | A13, FR7 | manual | Flat box at ruler distance, read serial | Within ±1 / ±1 / ±2 cm |
| S5-M02 | CLEAR → BLOCKED → CLEAR transitions | FR7, IF-S5-01 | manual | Move hand 50 → 20 → 50 cm | `>>> CLEAR -> BLOCKED` at ≤ 30 cm, back to CLEAR after > 35 cm |
| S5-M03 | Sensor unplugged → FAULT | FR12, A13 | manual | Pull Echo wire while running | `>>> ... -> FAULT` within 300 ms |
| S5-U09 | Median of 3 removes a single spike | A14 | auto | `subsystem5_test.c` | `[TEST] S5-U09 PASS` |
| S5-U10 | Driver errors map to fault reasons | A13 | auto | `subsystem5_test.c` | `[TEST] S5-U10 PASS` |
| S5-U11 | Ping ≤ 25 ms, period ≤ 200 ms, decide ≤ 5 ms | A15 | auto | `subsystem5_test.c`; copy the `timing:` line | `[TEST] S5-U11 PASS` |
| S5-M04 | Echo stuck high → FAULT | A13 | manual | Touch Echo wire to 3V3 (not 5V) while running | `... -> FAULT (echo stuck high)` |
| S5-M05 | Sensor power removed → FAULT, then recovers | A13 | manual | Unplug sensor VCC, wait 1 s, plug back in | `-> FAULT (no echo)`, then `-> BLOCKED/CLEAR` |
| S5-M06 | Worst-case data age | A15 | manual | Run 1 min, copy the last `ultrasonic: timing` line | Record `worst data age` for the stop-distance calculation |
| S5-M07 | Beep feedback | — | manual | Hand 50 → 20 → 50 cm | 1 beep on BLOCKED, 2 beeps on CLEAR |
| S5-U12 | Worst-case detection → stop command ≤ 200 ms | Tribunal 1 "Obstacle Stop Priority", A15 | auto | `subsystem5_test.c`; also the `stop budget` line every 5 s | `[TEST] S5-U12 PASS` |
| S5-U13 | Echo edge interrupt live (≥ 2 per valid ping) | NFR5, Week 6 task table (Eecho) | auto | `subsystem5_test.c` (S5_ECHO_IRQ = 1) | `[TEST] S5-U13 PASS` |
| S5-U14 | Stop-distance calculator includes braking + margin | A15, Section 6.3 | auto | `subsystem5_test.c` | `[TEST] S5-U14 PASS` |
| S5-M08 | IRQ vs polled distance agree | NFR5 | manual | Box at 30 cm: read 10 values with S5_ECHO_IRQ 1, then 0 | Means within 1 cm |
| S5-M09 | Nothing in range does not FAULT | A13 | manual | Point sensor at open space > 3 m for 5 s | INFO out of range, state stays CLEAR (FAULT = sensor holds Echo too long) |
| S5-U15 | Servo angle → pulse, clamped, within safe limits | A15 | auto | `subsystem5_test.c` | `[TEST] S5-U15 PASS` |
| S5-U16 | Synthetic 10 cm box: width within +5/−2 cm, a side free | FR8, FR9 | auto | `subsystem5_test.c` | `[TEST] S5-U16 PASS` |
| S5-U17 | Box + wall 15 cm left: wall not merged, chooses RIGHT | FR8, FR9 | auto | `subsystem5_test.c` | `[TEST] S5-U17 PASS` |
| S5-U18 | Wall straight across: no side → stay stopped | FR9, Section 6.3 | auto | `subsystem5_test.c` | `[TEST] S5-U18 PASS` |
| S5-U19 | Invalid scan never gives a side | FR12 | auto | `subsystem5_test.c` | `[TEST] S5-U19 PASS` |
| S5-U20 | Real scan of a 9 cm box at 30 cm: width within +5/−2 | FR8, A14 | auto | `subsystem5_test.c` (data from 26/10 bench scan) | `[TEST] S5-U20 PASS` |
| S5-M10 | Servo centre and direction | A15 | manual | Power up, watch start-up sweep | Sensor faces straight ahead at the end; sweeps left first. Adjust `S5_SERVO_US_CENTER` / `S5_SERVO_REVERSED` |
| S5-M11 | Servo settle time | A15 | manual | Lower `S5_SERVO_SETTLE_MS` until distances at the same angle start to vary | Record the smallest reliable value |
| S5-M12 | Real object width | FR8, A14 | manual | Boxes 5 / 10 / 20 cm wide at 30 cm, centred and at ±30° | `scan: width` within +5/−2 cm; calibrate `S5_BEAM_HALF_DEG` |
| S5-M13 | Bypass side with a wall | FR9, A16 | manual | Box at 30 cm, book/wall 10 cm to its left | `bypass RIGHT`; wall straight across → `NONE` |

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| YYYY-MM-DD | S5-U01 | `abc1234` | | PASS / FAIL | `logs/YYYY-MM-DD_….txt` | |
| 2026-10-26 | S5-M12 | (uncommitted) | Bryan | FAIL → calibrated | serial log, 13:49 scan | 9 cm box @30 cm read 23 cm with beam 8°/margin 5. Set beam 17°, margin 3 → same data gives 11 cm (+2, in spec). Re-test on hardware. |
