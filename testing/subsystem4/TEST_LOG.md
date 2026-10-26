# Subsystem 4 — test log

**Subsystem:** Terrain sensing  ·  **Student ID:** 2500309  ·  **Code:** `app_program/subsystem4/`

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| S4-U03 | stationary level calibration | terrain algorithm | auto | `subsystem4_test.c`: 25 synthetic samples | `[TEST] S4-U03 PASS` |
| S4-U04 | failed sensor invalidates output | terrain algorithm | auto | `subsystem4_test.c`: invalid sample after calibration | `[TEST] S4-U04 PASS` |
| S4-H01 | calibration, hump transitions, filtering, recovery, faults, saturation, clock rollover, fake odometry | terrain algorithm | host | `bash tools/test_terrain.sh` | `All terrain tests passed.` |
| S4-I01 | terrain publishes invalid (not zero) height without odometry | IF-R3 | manual | Flash; read telemetry `hump.flags` | VALID bit clear, fault bit 8 set |
| S4-HW01 | real LSM303D readings and reconnect | I2C1 GP2/GP3 | manual | Flash; calibrate level; tilt; unplug/reconnect sensor | pitch responds, invalid on disconnect, recovery at original level |

S4-U01 and S4-U02 are retired with the monitor template; their IDs are not reused.

*Method:* **host** = executable run on the development computer;
**auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| 2026-10-26 | S4-H01 | working tree | coding assistant | PASS | `logs/terrain-host.txt` | Host algorithm tests only; not a hardware result. |

S4-U03/S4-U04 and S4-HW01 have not been executed on hardware.
