# Subsystem 3 — test log

**Subsystem:** Line following (3 IR)  ·  **Student ID:** 2500239  ·  **Code:** `app_program/subsystem3/`

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| S3-L01 | fresh classified samples published | IF-R1 | auto | `subsystem3_test.c` (complete WHITE/BLACK prompts) | `[TEST] S3-L01 PASS` |
| S3-L02 | three-channel calibration contrast ≥200 counts | A7 | auto | `subsystem3_test.c` | `[TEST] S3-L02 PASS` |
| S3-L03 | error sign: left −, centre ≈0, right + | FR2 | manual | Move line under sensors; read telemetry `line.err` | monotonic sign change |

Template test IDs (S3-U0x) are retired with the example code.

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| YYYY-MM-DD | S3-U01 | `abc1234` | | PASS / FAIL | `logs/YYYY-MM-DD_….txt` | |
