# Subsystem 1 — test log

**Subsystem:** WiFi/MQTT telemetry  ·  **Student ID:** 2500299  ·  **Code:** `app_program/subsystem1/`

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| S1-T01 | status snapshot formats as JSON | IF-R6 | auto | `subsystem1_test.c` | `[TEST] S1-T01 PASS` |
| S1-T02 | undersized buffer rejected (no overflow) | IF-R6 | auto | `subsystem1_test.c` | `[TEST] S1-T02 PASS` |
| S1-T03 | bounded event queue delivers an event | IF-R6 | auto | `subsystem1_test.c` | `[TEST] S1-T03 PASS` |
| S1-M01 | ≥5 Hz delivery, sequence gaps logged | FR11, A1 | manual | `NET=lwip MQTT=1`; subscribe `robot/IS01/telemetry` 30 min | ≥5 msg/s while connected |

Template test IDs (S1-U0x) are retired with the example code.

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| YYYY-MM-DD | S1-U01 | `abc1234` | | PASS / FAIL | `logs/YYYY-MM-DD_….txt` | |
