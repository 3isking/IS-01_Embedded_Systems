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

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| YYYY-MM-DD | S5-U01 | `abc1234` | | PASS / FAIL | `logs/YYYY-MM-DD_….txt` | |
