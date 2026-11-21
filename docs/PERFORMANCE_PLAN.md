# Robot-side processing-efficiency plan

## Scope

**Optimize the RP2040 robot, not the laptop.** Laptop decoding speed and browser
rendering are out of scope. Keep expensive barcode interpretation on the laptop;
use its extra resources to avoid adding processing to the robot.

Reviewed baseline: commit `351c202c`, using the graph report to locate hot paths
and then reading the implementations. No production code, tuning, task priority,
sampling rate or safety limit has been changed. The earlier laptop-oriented
benchmark tool was removed; this change contains only the plan.

“Functional effect” below means changes to sensor data, diagnostics, delivery,
or robot behavior, not the size of a source edit. “None intended” still requires
regression tests and hardware measurements; it is not a guarantee of zero risk.

## Robot-side findings

### Existing architecture worth preserving

- Line acquisition: nominal **2 ms**; motor control: **10 ms**; terrain: **20 ms**.
- In the default SMP build, line acquisition, USB and WiFi are pinned to
  **processor 1 / core 0**; motor control is pinned to **processor 2 / core 1**.
  Line priority 14 is higher than USB 20 and WiFi 21. A slow network callback
  does not automatically block the line task, but IRQ masking, shared locks,
  bus contention and service starvation still matter.
- Acquisition and motor control do not format JSON or call the network.
- Capture and telemetry queues are bounded, with nonblocking producer sends.
- Encoder reads retry at most eight times; do not replace this with an
  unbounded spin or remove validity checks.
- Ultrasonic echo acquisition uses an IRQ/event wait by default. Only the
  short trigger pulse masks interrupts; retain this design.
- lwIP/CYW43 must remain with its one owning task. Moving work to the other core
  is not a free optimization: the motor task and peripheral ownership must stay safe.

Sources: `app_program/subsystem3/line_sensors.c`,
`app_program/subsystem2/task_motor.c`, `app_program/subsystem2/drv_encoder.c`,
`lib/libwifi/sysdepend/pico_rp2040/cyw43_utk_kernel.c`,
`lib/libtm/sysdepend/pico_rp2040/usb/usb_console.c`.

### Confirmed avoidable work / service problems

1. **Software division/remainder exists in the compiled acquisition path.**
   ARM object inspection shows `__aeabi_uidivmod` calls for run-ring indexing,
   plus signed/unsigned division helpers. The linked unsigned divider is a
   software shift/subtract routine, not an automatic hardware-divider call.
   The live run ring has capacity 384: `% 384` is not a power-of-two mask.
   There are opportunities to remove remainder operations without changing capacity.
2. **Debug normalization is done every line sample, but its current record is
   published only every 500 ms.** `debug.level` is not used for sensor decisions;
   compute it only when producing that status record, using the same final sample.
3. **Byte-at-a-time copying happens while serial/USB ring locks are held.**
   These locks preserve interrupt state. Shortening equivalent copies is more
   useful to capture determinism than merely making a low-priority task faster.
4. **The motor driver repeats floating-point PWM conversion for commands that
   can remain unchanged over many 10 ms cycles.** Cache only the conversion;
   never skip validation, stop checks, direct-reversal checks or lease refresh.
5. **Raw timing/event delivery still uses a 500 us gate after status publish.**
   `mqtt_utk.c` comments report 1–4 ms status publishing on the robot; this was
   not remeasured here. Host tests reproduce timing/event starvation when
   status alone exceeds the gate. The newer ADC stream deliberately bypasses
   that gate. Making every stream use it again would regress ADC delivery.
6. **ADC/log publishing is count-bounded, not globally time-bounded.** Three
   ADC packets and two log chunks can run after status/events. Measure callback
   and radio-poll latency before increasing those limits.

Do not assume repeated source expressions imply repeated machine work: the
compiled motor task already reuses the two total-wheel travel conversions
between distance and heading. A cosmetic source refactor there is not a
proven optimization. Other 64-bit divisions remain, but their presence alone
does not establish a missed-deadline cause.

### RAM and traffic baseline

Current SMP + USB + lwIP/MQTT cross-build succeeds at `-O2`:

| Build output | Bytes |
|---|---:|
| text | 375,880 |
| initialized data | 616 |
| reported BSS, including vector storage | 91,460 |

These are linker/tool totals, **not free-heap measurements**. Task stacks and
kernel message-buffer storage are allocated at runtime from the remaining
system area. The linker RAM region is 256 KiB; do not treat unused static BSS
headroom as entirely available application memory.

- The 125-entry raw ADC queue reserves about **24,000 bytes** including message
  overhead (current batch layout: 188 bytes). It intentionally retains about
  20 s of nominal ADC samples while WiFi joins.
- Six prepared ADC packet slots reserve another **3,096 bytes**.
- Nominal 2 ms sampling, averaging pairs and 40 samples per packet means
  **6.25 full ADC packets/s**. A header comment assumes five; use the measured
  rate when sizing/draining. Partial batches can increase packet overhead.
- ADC publishes are capped at three per nominal 200 ms tick: at most 15 full
  packets/s before callback duration, radio polling and backpressure.
- Threshold timings can drain at most 12 runs per nominal 200 ms, provided the
  time gate allows them. More buffering cannot fix sustained starvation.
- `MQTT_OUTPUT_RINGBUF_SIZE` is 1,024 bytes. Do not enlarge packet/burst sizes
  without checking transport admission, RAM, retry behavior and fragmentation.

Sources: `app_program/subsystem3/barcode_adc.h`,
`app_program/subsystem1/telemetry.c`, `app_program/subsystem1/telemetry_net.h`,
`lib/liblwip/sysdepend/pico_rp2040/mqtt_utk.c`,
`lib/liblwip/sysdepend/pico_rp2040/lwipopts.h`,
`etc/linker/pico_rp2040/tkernel_map.ld`.

## Ranked changes: no intended functional effect -> large effect

Benefit ratings are engineering estimates, not measured MCU speedups.

| Rank | Functional effect | Proposed robot-side change | Expected benefit / conditions |
|---|---|---|---|
| R0 | None to sensing/control | Record existing `TIMING us:` / `OUTPUT:` counters and queue/drop statistics under a repeatable target workload before editing. Separate startup from steady-state. | Establish where robot CPU time, IRQ latency, RAM and backlog are actually spent. No new per-sample printing. |
| R1 | None intended | Replace bounded `% 384` run-ring address calculations with a conditional subtraction/wrap helper. Keep the 384-entry capacity. | Removes software remainders in acquisition/batch copy paths. Prove every input is below twice capacity; retain full/wrapped/overflow behavior. Do not change capacity to 512 merely to get a mask. |
| R2 | None intended | Compute debug-only GP28 normalized level at the 500 ms status handover, not every 2 ms sample. Continue collecting required edge/error/min/max counters. | Cuts this diagnostic division from nominally 500/s to about 2/s, while keeping the emitted level for the last sample equivalent. Thresholds and raw streams stay unchanged. |
| R3 | None intended | Use at most two contiguous copies for wrapped serial/USB ring transfers instead of per-byte index updates, retaining the existing locking and admission policy. | Shorter interrupt-preserving critical sections and less memory-loop overhead. Measure IRQ/lock maxima; the kernel's memcpy implementation may limit the gain. |
| R4 | None intended | Cache the motor driver's exact PWM conversion for repeated valid duties. Keep the float API/fallback and all per-cycle safety checks. | Avoids repeated soft-float gain/scaling for unchanged commands. Preserve current PWM register values, polarity, saturation, fault handling and 30 ms lease refresh exactly. Do not skip whole motor iterations. |
| R5 | None intended; only if profiling justifies it | Add a small coherent encoder-position snapshot API for ADC capture, avoiding copies of unused glitch/diagnostic fields while keeping the same validity checks, barriers and bounded retries. | Small reduction in the 500 Hz line path. Preserve sample/position midpoint semantics; reading only every second tick is not equivalent. Leave full motor snapshots unchanged. |
| R6 | Small: diagnostic availability | Make the duplicate threshold-timing stream and quiet debug/routine reports explicitly optional when raw ADC is the chosen barcode interface. Allocate their queues only in profiles that use them. | Less capture/IPC/formatting/radio work and some SRAM savings. Loses a diagnostic comparison stream, so opt-in/out must be explicit. Do not disable steering, raw ADC, encoder position, important faults or drop reporting. |
| R7 | Moderate: delivery timing/fairness | Replace the status-first 500 us starvation policy with measured bounded per-stream service across network-owner polling passes. Preserve rejected packets, give important events service, and let optional logs yield first. | Fixes a confirmed service-policy problem and controls network bursts. Keep enough ADC drain margin to exceed its measured production rate. Do not just raise WiFi priority above acquisition or restore a tiny gate for all streams. |
| R8 | Moderate: wire format / latency | Move more representation work to the laptop: versioned binary ADC payloads instead of hex JSON, with explicit endianness/schema. Consider batching changes separately. | Four packed sample bytes versus seven ASCII hex characters: ~43% less sample-body traffic before headers, plus less formatting. Number of radio publishes also matters; no assumed proportional CPU speedup. Update the laptop parser to accept the robot's simpler format, without optimizing laptop speed. |
| R9 | Moderate: capture/replay policy | Tune raw queue depth and catch-up policy only after measuring heap headroom, startup join time, queue age and production/drain rates. Prefer lossless internal packing if RAM is the actual constraint. | Can reduce RAM or stale backlog, but reducing the current 20 s startup buffer discards a deliberate capability. Oldest-first versus freshest-first changes which scans survive. Agree that trade-off explicitly. More RAM is not a cure for an underserviced queue. |
| R10 | Large: acquisition architecture/timing | If software-scheduled sampling still misses edges, use hardware-paced ADC FIFO/DMA and bounded blocks, keeping GP26/27/28 under one ADC owner and aligning encoder positions to sample time. | More deterministic acquisition and less polling/scheduler dependence. Requires new overrun, timestamp, channel-order and ISR validation. Avoid an interrupt/context switch for every individual ADC conversion. |
| R11 | Large: sensor/control outputs; defer | Change sample/terrain/control periods, ADC decimation, filtering or math approximations; redesign shared state/core affinity only if target evidence demands it. | May reduce robot work, but can miss narrow bars, alter spatial widths/ramp readings or increase stop latency. Not a first-line performance optimization. Keep peak finding/character fitting on the laptop rather than moving them back to the MCU. |

## Recommended execution order

The table is ordered by functional impact, not urgency:

1. R0, then R1–R3: straightforward hot-path/critical-section cleanup with exact
   equivalence tests and no intended data or control changes.
2. R7 early if telemetry is being lost/delayed: it fixes starvation rather than
   assuming the robot is CPU-saturated.
3. R4–R5 only if motor/line target measurements justify the added caching/API
   complexity. R6 is a deliberate diagnostic-profile choice.
4. R8–R9 only if radio/RAM/backlog measurements justify changing interfaces or
   retention. R10–R11 need a separate acquisition/safety design review.

Do not remove encoder feedback, increase glitch/stall allowances, raise the
20 ms continuity reset or 30 ms motor guard, change duties, or slow sensing
just to make performance counters look better. Those alter functionality or
hide overload; they are not free optimizations.

## Validation before accepting an improvement

### Software evidence already collected

- `bash tools/test_barcode.sh` passes: the on-robot decoder, diagnostics and four
  telemetry/capture C suites, plus 21 display-only dashboard tests (raw timings,
  ADC trace, decoder view, routes). The maximum-width JSON fixtures are 445
  (raw ADC) and 505 (decoder) bytes, each within a 512-byte buffer.
- `bash tools/test_robot.sh` (MinGW gcc) stops at `test_usb_irq`, whose ARM
  `wfi` instruction cannot assemble on the host. The tests after it (barcode
  thresholds, the JSON bounds and terrain) pass when run separately. Resolve or
  isolate that baseline issue before claiming full-suite verification.
- `bash tools/vscode/build.sh NET=lwip MQTT=1` succeeds for the current SMP build.
  Assembly inspection confirms arithmetic helpers and current task paths,
  but supplies no cycle measurements or proof of real-time deadlines.

### Per-change regression gates

- Run the capture, telemetry and control tests; add randomized ring wrap/full/
  overflow comparisons for R1 and byte-for-byte ring copy parity for R3.
- For R2, compare emitted status values under valid/invalid ADC, both sensor
  polarities and weak contrast. Do not accidentally remove edge/error evidence.
- For R4, compare PWM outputs across the full supported integer-duty range and
  representative fractional commands; test zero, saturation, reversal, faults,
  timed expiry, unchanged-command refresh and driver restart state.
- For R5, test ISR interleaving, invalid/not-ready/snapshot-busy feedback and
  position timestamp alignment. Never trade coherent feedback for fewer loads.
- For R7, slow status must not indefinitely suppress timings/events; ADC must
  still receive enough service. Test full transport, rejected-packet retry,
  callback bounds, disconnect, reconnect and logs under overload.
- Preserve raw timing/ADC values, encoder positions, calibration polarity,
  sequence/drop accounting and wrap behavior in all lossless changes.

### Required measurements on the robot (not yet done)

Use the same duties, thresholds, sample periods, input barcode and wiring in
baseline and candidate trials. Start with wheels lifted. **Current `S5_BENCH=1`
is bench wiring; check the physical pinout before flashing.** No firmware was
flashed as part of this review.

For startup and a fixed steady run, measure:

- line/motor/terrain start-gap maxima and late-count deltas; work maxima include
  preemption, not just CPU execution;
- line gaps over the existing 20 ms continuity limit, motor gaps approaching
  the existing 30 ms guard, and actual ADC/encoder snapshot rates;
- time spent in acquisition, snapshot/IPC, formatting and publishing; add
  bounded diagnostic histograms only when maxima cannot answer the question;
- IRQ/serial lock duration, encoder invalid/glitch counts, echo capture errors;
- free kernel heap, minimum stack headroom and per-queue high-water/age;
- input/output sample totals and sequence/drop gaps, including reconnect catch-up;
- fault-stop response and bar/letter recovery from the unchanged laptop decoder.

Repeat with USB absent/not reading, normal USB+MQTT traffic, diagnostic load,
a slow/unavailable broker and reconnect bursts. Existing counters are already
printed every five seconds by `app_program/subsystem1/subsystem1.c`; avoid adding
hot-path serial logging that changes the measurement.

Success means lower relevant MCU work/critical-section time or RAM usage,
without new unexplained sample loss, worse motor deadlines, weaker safety or
changed readings for zero-effect changes. There are **no claimed percentage
MCU speedups until these target measurements exist**. Runtime/timing changes
on a dual-core system need hardware checks even when all host tests pass.
