# Integration — test log

Tests that two or more subsystems work together. There is one test (or more) for every interface listed in TEAM.md section 5. Both owners agree on the test and sign off the result.

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| INT-H01 | start dwell, steering, obstacle holds, sensor fault recovery, hard stop latches, rollover, line classifier, telemetry bound | FR2, FR7, FR12, IF-R1..R6 | host | `bash tools/test_robot.sh` | all asserts pass |
| INT-R01 | obstacle overrides line following | FR7, FR12, IF-R2/R5 | manual | Wheels lifted, drive enabled, follow line; hand at 25 cm | both wheels stop; mode 4; fresh CLEAR permits resume |
| INT-R02 | line loss > 300 ms stops | FR2, FR12 | manual | Wheels lifted; lift centre sensor off line | stop within ~300 ms; mode 5 |
| INT-R03 | Echo unplugged while driving | FR12, A13 | manual | Wheels lifted; disconnect Echo | stop; range st 3 |
| INT-R04 | telemetry vs motor timing | NFR4, A2 | manual | Run with and without `NET=lwip MQTT=1`; compare `ctl.gap_max`, `ctl.miss` | gap_max ≤ 11 ms in both |
| INT-R05 | no remote command path | FR1, A3 | manual | Publish to any topic during a run | no effect; no subscription exists |
| INT-R06 | shared fault byte not lost | Tribunal | manual | Unplug ultrasonic while toggling WiFi | range and network bits both visible in telemetry |
| INT-H02 | real sensor stop flags withdraw without clearing other owners; recovery cannot re-latch itself | FR12 | host | `bash tools/test_robot.sh` | all stop-flag and recovery assertions pass |
| INT-H03 | temporary ultrasonic bypass versus enabled protection | FR12 / debug override | host | `bash tools/test_robot.sh` compiles both switch values | bypass ignores range for startup/hold/fault/recovery, preserves real telemetry, and retains line/motor stops; enabled mode retains normal protection |
| INT-R07 | sensor fault auto-recovery | FR12 | manual | Secure wheels off ground; disconnect Echo, observe FAULT_STOP, reconnect with path clear and line healthy | zero duty during fault and 1 s recovery dwell; only then resumes; blocked/stale/bad input prevents resume |
| INT-R08 | permanent fault still inhibits | FR12 | manual | Secure wheels off ground; induce motor/watchdog or system stop, then restore healthy sensor data | remains FAULT_STOP until local reset |
| INT-H04 | lightweight telemetry isolation and exact barcode ADC thresholds | telemetry overhead / FR2, FR7, FR11, FR12 | host | `bash tools/test_robot.sh` | real formatter/ring/queues/MQTT callback pass overflow, reentrancy, timestamps, backpressure and budgets; sensor flag clears skip healthy samples and retain concurrent/retry requests; threshold equivalence passes |
| INT-01/02 | retired with template producer/consumer/monitor | — | — | — | no longer run |

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| YYYY-MM-DD | INT-R01 | `abc1234` | | PASS / FAIL | `logs/YYYY-MM-DD_….txt` | |
| 2026-10-26 | INT-H01 | working tree | coding assistant | PASS | `logs/robot-host.txt` | Host policy tests only; no hardware result. |
| 2026-11-03 | INT-H01..H04 | working tree | coding assistant | PASS | `logs/lightweight-telemetry-host.txt` | Host regression suite; new telemetry tests also passed ASan/UBSan. Firmware builds: SMP=0/1 MQTT, TEST=1, and WIFI=none. No hardware/timing result; S5_BENCH=1 warning preserved. |
