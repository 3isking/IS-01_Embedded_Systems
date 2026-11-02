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
| S4-I01 | retired: odometry dependency replaced by tilt calibration | IF-R3 | manual | Historical test only | No longer applies |
| S4-H02 | tilt rise/hold/positive descent/level, no encoder dependency, known/unset height calibration, small ramps, retained peaks, faults/recovery, overflow, rollover | terrain algorithm | host | `bash tools/test_terrain.sh` (reference 0, 1000, 125 cdeg) | All three reference configurations pass |
| S4-I02 | 1 cm reference calibration and serial tilt | IF-R3 | manual | Level/still boot; traverse 1 cm ramp; record serial peak; enter reference in `terrain_config.h`; rebuild; repeat | Before reference: tilt_ok=1, height_ok=0. After reference: peak=10 mm, height_ok=1; COMPLETE without negative tilt |
| S4-H03 | D/DLHC-compatible ID detection, both addresses, scaling, configuration readback, NACK/timeouts/short reads, reconnect and idle-pin diagnostics | IMU driver | host | `bash tools/test_terrain.sh`, real driver with fake RP2040 registers | IMU driver tests passed; unknown IDs never programmed |
| S4-H04 | production preset baseline, measured 10/23 mm knots, interpolation continuity, raw log samples, noise, tilted/moving startup, recovery and retained maxima | terrain calibration | host | `bash tools/test_terrain.sh`, `test_terrain_calibration.c` without config overrides | Both measured references map to 10/23 mm, rest=0, no startup motor gate, debug defaults off |
| S4-H05 | serial report producer integration, one result per completed ramp, per-ramp rather than all-time maximum, no premature/invalid/simulated reports, busy snapshot publication | terrain IO / telemetry | host | `bash tools/test_terrain.sh`, `test_ramp_report.c` with real terrain + IO and fake RobotState/queue sink | Exactly one result for 10/23/10 mm ramps; faults/bounces ignored; busy publication does not lose result |
| S4-H06 | driving disturbances: bounded acceleration rejection, no false peak/level completion, flagged estimates, hard fault on long gaps, level recovery while moving, concise fault/recovery events | terrain / reporting | host | `bash tools/test_terrain.sh`, algorithm and producer tests with injected 1.5 g impacts | Short impacts preserve peak with estimate flag; long/read/timing faults discard partial run; moving healthy-level recovery works |
| S4-H07 | complete movement decoupling: three-argument IMU/clock API, no motor adapter or test odometry, optional zeroing uses IMU stability only, output-only publisher | terrain / IO | host | `bash tools/test_terrain.sh`; report fixture deliberately has no motor/snapshot types or read stubs | All calibration/detection/recovery/report tests compile and pass with IMU inputs alone; failed publication does not lose result |
| S4-H08 | unavailable-only late-connection diagnostics, fresh absolute pitch/baseline/recovery progress, missing-read freshness, two-second rate limit and rollover, no simulated/healthy spam | terrain / reporting | host | `bash tools/test_terrain.sh`; producer fixture records unavailable packets | Current diagnostic fields preserved; missing data marked invalid; no more than one reminder per two seconds; healthy/simulated output quiet |
| S4-HW03 | validate calibrated ramp heights | terrain height | manual | Normal firmware, IMU debug off; inspect telemetry on level, 1 cm and 2.3 cm ramps; traverse and return to level | h=0/10/23 mm near references; one `RAMP: detected; max height=...` line per valid completed ramp, no repeated/verbose IMU lines |
| S4-HW02 | real module auto-detection and raw data | I2C1 GP2/GP3 | manual | Read BUS/PROBE/RAW lines; verify chip ID/address, rest norm near 1000 mg, changed tilt, disconnect/reconnect | Correct device selected; explicit errors on disconnect; valid readings on reconnect |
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

The supplied user serial capture confirms LSM303D ID 0x49 at 0x1d, healthy raw
reads (norm ~1.02 g), and changed tilt. It does not cover all S4-HW02 steps
(e.g. disconnect/reconnect). S4-U03/S4-U04, full S4-HW01/S4-HW02, S4-I02 and
S4-HW03 remain unverified on hardware with the calibrated firmware.
The driving log transitions from robot faults=1 (network only) to faults=9
(network + terrain invalid) while motor mode remains FOLLOWING. That identifies
a terrain invalidation, but not its sensor/timing/acceleration cause; new concise
fault events expose the reason. Physical driving validation of the disturbance
handling remains open. S4-H06 passes with synthetic impact/gap injection.
S4-H08 passes with synthetic samples and recorded diagnostic packets. The latest
user capture starts with terrain already invalid and lacks the original fault
transition. Its actual sensor/timing/baseline cause remains undetermined until
unavailable-status readings are collected. No height or calibration thresholds
were relaxed by the diagnostic update.
S4-H07 passes with the IMU-only API and an output-only RobotState/queue fixture;
there is no motor subsystem or snapshot reader in the fixture. The obsolete
fake-odometry files are retired. Hardware decoupling validation remains open.
S4-H05 passes with the real producer and algorithm plus fake publication/queue
sinks. Actual RTOS queue timing and USB Serial still require hardware testing.
S4-H04 passes using synthetic samples and the supplied raw calibration groups;
this fits the given data, not independent evidence of physical height accuracy.
S4-H03 passes with fake registers; it does not validate physical wiring or bus timing.
S4-H02 host tests and normal firmware build passed during the tilt rewrite;
this is not evidence of physical calibration accuracy. The build retains the
pre-existing `S5_BENCH=1` pin-map warning; verify that separately before flashing.
