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
| S2-H01 | encoder edge arriving during IRQ acknowledgement | encoder capture / FR12 | host | `bash tools/test_robot.sh`; fake MMIO injects a second edge during ACK | both edges counted exactly once, no false invalid transition; actual two-bit/both-polarity captures still invalidate and preserve first-fault evidence |
| S2-H02 | USB NVIC and shared GPIO capture ordering | capture latency / FR12 | host | `bash tools/test_robot.sh`; real USB shim with fake NVIC/timer, real GPIO registration | USB priority 3 before enable/re-enable, other IRQ priorities untouched; encoder callback first; USB timing handles wrap |
| S2-H03 | ARMv6-M word-only NVIC access | capture latency / port | host + cross-build | `bash tools/test_robot.sh`; `python3 tools/verify_nvic_access.py build_make/<firmware>.elf` | real BSP and USB paths preserve all packed neighbours/masks and use aligned word accesses; no byte/halfword instructions in checked NVIC routines |
| S2-R01 | encoder counts during motor-inhibited hand rotation | encoder signal/capture | manual | TEST=1, verify drive=0, slowly rotate each wheel separately | valid counts, no invalid captures; actual USB/GPIO priorities 3/2 |
| S2-H04 | explicit encoder-feedback bypass isolation | temporary open-loop mode / FR12 | host | `bash tools/test_robot.sh`; real motor task with feedback 0/1 and APP_TEST 0/1 | bypass drives/steers despite bad encoder feedback, keeps invalid odometry invalid; sensor/system/driver/control-gap stops remain; strict mode and TEST=1 inhibit as specified |

Template test IDs (S2-U0x) are retired with the example code.

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| YYYY-MM-DD | S2-U01 | `abc1234` | | PASS / FAIL | `logs/YYYY-MM-DD_….txt` | |
| 2026-11-03 | S2-H01 | working tree | coding assistant | PASS | `logs/encoder-capture-host.txt` | Injected ACK-window regression failed on the old driver and passes with latched-edge decoding. Host-only; no claim that hardware noise/latency is eliminated. |
| 2026-11-03 | S2-H01/H02 | working tree | coding assistant | PASS | `logs/irq-priority-host.txt` | Host regressions for lower-priority USB NVIC and capture-first GPIO dispatch. No on-target timing, USB enumeration, or physical encoder result claimed. |
| 2026-11-03 | S2-R01 | working tree v3 | user (reported) | FAIL | `logs/nvic-word-evidence.txt` | Left invalid at count 1316 with drive=0 test=1; right hand-rotation segment valid. USB hardware priority readback 0 revealed unsupported byte NVIC access missed by the old host mock. |
| 2026-11-03 | S2-H03 | working tree v4 | coding assistant | PASS | `logs/nvic-word-host.txt`; `tools/verify_nvic_access.py` | Corrected real BSP + USB word-only MMIO tests and built ARM access-width checks. Hardware readback and left-encoder retest still pending. |
| 2026-11-03 | S2-H04 | working tree v5 | coding assistant | PASS | `logs/encoder-bypass-host.txt` | Real task exercised with strict/bypass feedback and APP_TEST=0/1. User-requested bypass defaults to enabled; encoder fault is not repaired. No powered hardware result claimed. |
