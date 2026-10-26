# Integration — test log

Tests that two or more subsystems work together. There is one test (or more) for every interface listed in TEAM.md section 5. Both owners agree on the test and sign off the result.

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| INT-H01 | start dwell, steering, latched obstacle/line/stale/fault stops, rollover, line classifier, telemetry bound | FR2, FR7, FR12, IF-R1..R6 | host | `bash tools/test_robot.sh` | all asserts pass |
| INT-R01 | obstacle overrides line following | FR7, FR12, IF-R2/R5 | manual | Wheels lifted, drive enabled, follow line; hand at 25 cm | both wheels stop; mode 4; stays stopped after hand removed |
| INT-R02 | line loss > 300 ms stops | FR2, FR12 | manual | Wheels lifted; lift centre sensor off line | stop within ~300 ms; mode 5 |
| INT-R03 | Echo unplugged while driving | FR12, A13 | manual | Wheels lifted; disconnect Echo | stop; range st 3 |
| INT-R04 | telemetry vs motor timing | NFR4, A2 | manual | Run with and without `NET=lwip MQTT=1`; compare `ctl.gap_max`, `ctl.miss` | gap_max ≤ 11 ms in both |
| INT-R05 | no remote command path | FR1, A3 | manual | Publish to any topic during a run | no effect; no subscription exists |
| INT-R06 | shared fault byte not lost | Tribunal | manual | Unplug ultrasonic while toggling WiFi | range and network bits both visible in telemetry |
| INT-01/02 | retired with template producer/consumer/monitor | — | — | — | no longer run |

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| YYYY-MM-DD | INT-R01 | `abc1234` | | PASS / FAIL | `logs/YYYY-MM-DD_….txt` | |
| 2026-10-26 | INT-H01 | working tree | coding assistant | PASS | `logs/robot-host.txt` | Host policy tests only; no hardware result. |
