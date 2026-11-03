# Lightweight telemetry and acquisition timing

## Scope

**Encoder feedback is currently restored** (`ROBOT_ENCODER_FEEDBACK_ENABLE=1`):
sync trim and invalid-feedback/stall/wrong-direction stops are active. V5 also
retains an optional, explicitly selected value 0 for temporary open-loop
troubleshooting; it removes encoder-derived stops and sync trim, not the other
motor/system/line/range interlocks. See [details](../app_program/subsystem2/README.md).
Restoring protection does not repair the faulty encoder/cable.

The original change reduces telemetry-induced latency. Motor duties, steering policy,
nominal periods (line 2 ms, motor 10 ms, IMU 20 ms, range 70 ms), Code 39
acceptance rules, stop thresholds, and recovery policy are unchanged.
Version `lightweight-telemetry-v2 encoder-capture` additionally fixes a reproduced
encoder ISR snapshot/late-GPIO race and logs first-fault capture evidence. See
[encoder details](../app_program/subsystem2/README.md#encoder-capture-race-fix-and-first-fault-evidence).
Genuinely ambiguous captures still require a reset-only stop.
Version `lightweight-telemetry-v3 irq-priority` requested USB hardware IRQ priority
3 below GPIO at 2 and services encoder capture before Echo's kernel wakeup.
Hardware subsequently reported priority 0: byte NVIC accesses in both USB and
the inherited ARMv6-M BSP were unsupported on RP2040. Version
`lightweight-telemetry-v4 nvic-word` corrects both to aligned 32-bit accesses and
adds real BSP + USB word-only MMIO tests and an ARM disassembly check. Verify
`usb_irq_pri=3 gpio_irq_pri=2` on hardware before powered trials. This is separate
from task priorities; see the encoder README for limitations and validation.

Hardware performance is **not yet validated**. Host tests do not establish
on-target jitter, braking behaviour, USB enumeration, or radio throughput.

## Changes

- USB `tm_printf` formats a private stack record with interrupts enabled (unless
  the caller had already disabled them). It CRLF-translates and enqueues once,
  instead of locking across formatting and taking a ring lock per character.
- Records reserve room for a visible `[...]` truncation marker. Maximum record
  size is 512 bytes; oversized diagnostics no longer have unlimited length.
- USB ring admission is whole-record or drop. Full/absent/slow hosts never block
  producers. The ring is still 4096 bytes; each service pass drains <=256 bytes.
- Motor odometry/faults, motion-test messages, decoded barcode results, and
  ultrasonic runtime reports use fixed-size nonblocking records. An 8-record
  result/fault queue is separate from a 4-record routine queue. A low-priority
  logger drains <=4 important and <=2 routine records per 50 ms wakeup.
  Startup/calibration and stopped-scan output remain direct diagnostic calls.
- Barcode completion has a dedicated result path, independent of optional
  per-edge debug records. Ramp completion retains its existing separate queue.
- The low-priority status task prepares status and <=4 event JSON packets at a
  nominal 200 ms cadence. MQTT consumers only copy ready packets. Status is
  latest-only; it is not allowed to accumulate a stale backlog. Its `t` and `age`
  fields describe snapshot capture time, not eventual network delivery time.
- MQTT emits at most one status and four events per callback, with a 768-byte
  payload budget and an elapsed-time check before each additional event.
  The 500 us check is **not** a hard bound on a single `mqtt_publish` or on radio
  polling. One rejected event is retained for a later callback; rejected status
  is replaceable. Failures are counted, not printed/retried in a tight loop.
- Network connection callbacks no longer acquire RobotState. The status task
  applies connection transitions, retrying a failed state lock.
- Healthy line/range publication skips event-flag clears unless a sensor stop
  request is pending. Rare requests/withdrawals use atomic pending-bit updates;
  claims precede withdrawal so concurrent new requests are not forgotten.
  Failed withdrawals remain pending for retry. This removes a kernel call from
  the normal 500 Hz line-publishing path without changing recovery policy.
- Task priorities: motor 12; line 14; ultrasonic 16; terrain 18; USB 20; WiFi 21;
  status/JSON 24; diagnostics 25. USB/WiFi ownership and core affinity stay intact;
  every lwIP call still runs on the one network-owner task.
- Barcode ADC hysteresis uses precomputed exact integer boundaries. Normal
  acquisition avoids its old per-sample division. Debug-only normalisation is
  retained. Exhaustive contrast/boundary tests prove equivalence, including
  opposite polarity and integer truncation.

All queues/storage are bounded. Diagnostic overload may drop records; counters
make that visible. It must not cause a producer to wait. No telemetry path can
issue navigation commands. On SMP, shared overflow counters use the kernel's
atomic operation only on the rare overflow path, not for every sample.

UART-only T-Monitor calls retain the legacy implementation. USB+UART crash
mirroring runs outside the USB lock but still polls the UART FIFO: do not use
UART mirroring for timing-sensitive production runs. Crash output can still
format/enqueue without depending on a logger or a running scheduler; USB itself
still requires its service task to transmit, as before.

## Timing evidence

`TIMING us:` is emitted every five seconds by the status task:

- `gap_max`: maximum start-to-start acquisition/control interval.
- `work_max`: maximum elapsed work time, **including preemption**.
- `late`: interval exceeded its nominal period by more than 1000 us.
- `json` / `publish`: maximum preparation/callback elapsed time.

Counters live in `runtime_stats.c`, have one writer per record, and use aligned
32-bit reads/writes with no per-sample lock. Readouts are diagnostic snapshots,
not transactional control data. Timing subtraction handles hardware-timer wrap.
Startup IMU retries/calibration are included in cumulative maxima; compare the
same startup conditions or capture counter values before/after a steady run.
No percentile claim is made from maximum/counter-only instrumentation.

USB exports `tm_usb_enqueue_max_us` (enqueue elapsed time, including lock wait,
preemption before acquisition, and bounded ring copy), `tm_usb_records_dropped`,
and `tm_usb_dropped` (bytes), also printed as `OUTPUT:` every five seconds.
`OUTPUT:` also prints USB's latest NVIC enable/disable readback (`usb_irq_pri`,
expected 3), the live core-0 GPIO priority (`gpio_irq_pri`, expected 2), and maximum
USB handler+wakeup elapsed time (`usb_irq_max`, including preemption).
Generic diagnostic queue
overflow prints a rate-limited `DIAG: records dropped=...` notice. Existing ramp
and barcode-debug queue counters remain available. JSON `drop` includes raw/
prepared event drops and MQTT publish errors; it is not an end-to-end delivery
acknowledgement. MQTT remains QoS 0, as before.

## Verification

Run `bash tools/test_robot.sh`. Added host tests execute the real formatter,
USB ring, diagnostic queues, telemetry preparation/consumption, MQTT callback,
and barcode threshold logic using fake MMIO/kernel/network services. They cover
CRLF, truncation, reentrant formatting, ring wrap/whole-record rejection,
bounded USB service, real ARMv6-M BSP + USB word-only MMIO (all packed lanes,
IRQ enable/re-enable, neighbour/mask preservation), ISR timing/wrap, producer
overload, latest status, timestamp semantics,
connection transitions, backpressure, retained events, and time/byte caps.
Sensor-stop regression tests also cover skipped healthy flag clears, failed
withdrawal retries, and a new request arriving during withdrawal, through both
UP and stubbed SMP atomic paths. These sequential mocks do not establish
cross-core spinlock latency.

V5 also executes the real motor task in host tests with feedback enabled and
bypassed, plus TEST=1 in both settings. The bypass permits normal/turning commands
on invalid/stalled/reversing encoder input, but retains obstacle, bad/stale
line/range, system, driver and control-gap stops; invalid odometry stays invalid.
The full status-JSON bound check now includes the final comma-terminated format
literal (the old regex omitted it). `TELEM_JSON_MAX=512` accommodates the complete
507-byte conservative bound, including NUL and the new `ctl.encoder_fb` field.

Cross-compilation was checked for SMP=0 and SMP=1 MQTT builds, TEST=1, and a
WIFI=none/NET=none build. Added telemetry/console/USB/barcode tests also pass
AddressSanitizer and UndefinedBehaviorSanitizer on the host. Target GCC `-O2`
stack-usage inspection reports 552 bytes for `tm_printf`, 104 for its formatter,
376 for the status task and 720 for JSON preparation (individual frames, not
hardware stack high-water measurements). The status task retains its 2 KB stack.

Before flashing, check the existing `S5_BENCH` wiring selection. It is currently
1 (GP0/GP1), not the integrated GP6/GP7 map; this optimisation does not change it.
Do not blindly flash a bench-wired image onto differently wired hardware.

On hardware, hold driving settings constant and compare baseline vs this build:

1. Normal sensors with minimal diagnostics.
2. Normal serial output, then increased barcode debug/status traffic.
3. MQTT telemetry, then combined MQTT + serial load.
4. USB disconnected/host not reading; broker unavailable/reconnecting.
5. Check line gaps, motor deadlines, IMU gaps, invalid encoder transitions,
   echo capture errors, and barcode/ramp results. Also check USB enumeration
   and radio throughput after lowering service priorities.

Use wheels lifted first. Reset between comparable runs; log timing/drop counters
and sensor outcomes. Serial buffering and queuing improve isolation but cannot
restore ADC edges already missed by a software-polled sampler. If residual
acquisition jitter remains, hardware-paced ADC FIFO/DMA is a separate project.

Further control-state splitting, fixed-point motor conversion, and terrain-math
approximations were deliberately not bundled into this change: measure this
telemetry-focused improvement first, then justify any additional complexity.
