# Subsystem 2 — test log

**Subsystem:** Motor control (sole PWM writer)  ·  **Student ID:** 2502841  ·  **Code:** `app_program/subsystem2/`

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| S2-M01 | non-owner task cannot command movement | NFR6 | auto | `subsystem2_test.c` | `[TEST] S2-M01 PASS` |
| S2-M02 | outputs zero; no measured motion claimed | FR12 | auto | `subsystem2_test.c` | `[TEST] S2-M02 PASS` |
| S2-M03 | motor loop alive with drive inhibited | NFR4 | auto | `subsystem2_test.c` | `[TEST] S2-M03 PASS` |
| S2-M04 | wheel polarity and steering sign | FR2 | manual | Wheels lifted, drive enabled | both forward; sensor right of line → left wheel faster |

Template test IDs (S2-U0x) are retired with the example code.

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| YYYY-MM-DD | S2-U01 | `abc1234` | | PASS / FAIL | `logs/YYYY-MM-DD_….txt` | |
