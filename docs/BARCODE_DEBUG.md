# Barcode capture (top-level project)

## Current path: decoded on the robot

The robot decodes barcodes itself and needs no dashboard. In the 2 ms line task,
`line_sensors.c` feeds every GP28 sample with its wheel-encoder position to
`app_program/subsystem3/barcode_decode.h`. The decoder:

- uses distance for its primary fit, so the robot's stop-go motion at low duty does
  not stretch bars;
- finds every bar as a darkness peak, however faint (narrow bars only reach about
  half of black under the IR spot), and measures it between its half-height
  edges;
- fits `*A*`..`*Z*` frames in both directions, by edge widths and by peak
  heights, with a white margin of 3 narrow widths before and after.

If a distance fit fails, `barcode_pulse.h` can corroborate a frame using raw
pulse timing, darkness and wheel travel. A short extra pulse is only considered
at an end or between complete symbols. On `barcode-capture(6).json`, one pale
pulse lasted about as long as the wide ink. Rather than ordering bars on a 1 ms
difference, the fallback requires two distinctly darker bars per symbol and
allows at most one duration tie. It checks the three required wide gaps and
both stars against the same Code 39 masks as the primary fit. Up to two narrow
gaps, in different symbols, may be outliers only if they are *longer than the
wide band*, not merely difficult to classify. Conflicting alignments do not
confirm; the quiet margins include any extra pulse. Accepted frames report
`fit: "pulse"`. All these decisions are made on the robot.

A frame goes to the [junction instructions](ROBOT_INTEGRATION.md#barcode-junction-instructions),
to USB serial as
`BARCODE: *R* read forward, edge fit, error 0.120 narrow; narrow 1279 um, wide 3199 um`,
and, with the bars found, to MQTT `robot/IS01/barcode/decoder`.

Two raw streams remain for display: completed fixed-threshold black/white
durations (`barcode_capture.h`, `robot/IS01/barcode/raw`) and GP28's raw ADC
values at 250 Hz (`barcode_adc.h`, `robot/IS01/barcode/adc`). The dashboard
draws them and shades the robot's own bars on the ADC trace; it decodes nothing
and sends nothing to the robot. See the
[dashboard README](../tools/dashboard/README.md#barcodes-are-decoded-on-the-robot).
Run `bash tools/test_barcode.sh` and `python3 tools/dashboard/dashboard.py --demo`.

### Size envelope (host-validated, not a hardware guarantee)

Use standard Code 39 `*A*` through `*Z*` with one narrow inter-character gap.
The matrix in `testing/integration/test_barcode_decode.c` checks narrow modules of
30, 60 and 90 summed encoder counts (~1.02, 2.05, 3.07 mm), wide:narrow ratios
2, 2.5 and 3, and Gaussian spot sigma of 0.30 and 0.65 modules. Each cell tests
all letters in both directions, 1.2%-span noise, stop-go travel and two-count
wheel rock. Tested peak scan speed is ~77 mm/s (up to 4.5 counts/2 ms).
The 40-count/sample glitch guard is **not** a supported scan speed. Leave 10
narrow modules of blank paper on each side (as tested); the decoder requires
at least 3 **fitted** narrow modules of measured clear margin. Pausing doesn't add distance.

- **Spatial limits:** 3 counts per grid cell gives 10–30 cells per narrow;
  the seven-cell filter spans at most 0.7 narrow. The 256-cell edge ring is
  larger than even a 270-count wide bar (90 cells); a long quiet zone need not
  fit in the ring. The 40-cell closing rule also requires a drop below half
  peak, or can close earlier near white. The edge fit allows 16–4096 sixteenths
  of a cell per run; 30–270 counts is inside those bounds. Gap hysteresis uses
  calibrated contrast and noise, not physical width. An unresolved gap within
  sensor noise isn't evidence of two bars: no print-size guarantee below 1 mm.
- **Baseline:** at ratio 2 and sigma 0.65, 46/52, 47/52 and 52/52 decoded at
  30, 60 and 90 counts respectively. Every other cell: 52/52. All failures
  had 15 bars. Spot blur shifted half-height centres enough to make a printed
  2:1 ratio fit near 1.62:1. The peak-fit retry now permits an apparent ratio
  down to 1.6 only when every centre spacing agrees to within a third of the
  wide/narrow separation, and the retry is unique. No change to segmentation,
  margins, edge-fit ratio or ordinary peak-fit bounds. Result: 52/52 in each
  cell and zero frames on 144 blank, tape, partial and multi-letter negatives.
- **B capture:** `tools/replay_barcode_capture.py` splits four continuous ADC
  segments rather than joining by boot-local stream ID. In the last segment
  the card has 16 raw peaks (all >1.02 black; intervening minima ≤0.81), and
  the firmware replay agrees with Pico bar reports 2–17 to within four counts.
  This isn't a 15-bar `*B*`, regardless of scale. The capture alone can't
  distinguish wrong printing from a physical artifact or scan path. Do not
  use it as a positive fixture without independently checking the card.

### After GP28 was moved: a different P failure

`testing/integration/fixtures/p_moved_gp28.inc` is the continuous 250 Hz
capture matching the 18-bar P screenshot, cropped to encoder positions
3952–7330 (white on both sides). Replay with stored calibration 210/3300:
18 bars, no stream break, no confirmed frame. The final ten bars fit the
payload and closing star of a backward P. For the candidate opening star,
measured ink widths are **59, 64, 23, 103, 24** counts in replay (rounded
edges); the required order is narrow, wide, wide, narrow, narrow. In a
host-only diagnostic, granting clear margins still doesn't fit; substituting
the intact five-bar star from the other end **does** fit P. No such substitution
is allowed on the Pico.

A replay sweep of white ADC 150–250 (step 25), black 2800–4000 (100),
minimum swing 20–140 (10), valley ceiling 550–950 (100) and dark-gap drop
100–300 (50) yielded no frame in any of 21,125 combinations. White paper
before the symbol had median raw ADC 199. This is evidence against changing
one global threshold, not proof of the mechanical cause. Ensure the **new
GP28 position** crosses plain paper, then all the bars at mid-height on a
straight path. Check clearance from tape, captions and the card edge. If
that is already the case, compare a raw export from a second pass rather
than widening template tolerances or making the decoder assume a star.

### Cause: GP28 is off-centre and the robot steers across the card

A later live export of the same P card (two passes, same direction) shows
it. The opening star reads cleanly both times (narrow ~60, wide ~175 units),
but the rest of the frame comes out about 370 units (~13 mm) shorter than
that scale predicts. One narrow bar measured 61 units in one pass and 115 in
the other. A printed card can't change size, so the wheel-sum position wasn't
GP28's own travel. GP28 sits beside the line, and line following keeps turning
the robot, which moves an off-centre sensor forward or back by
offset × heading change.

The decoder now takes GP28's travel from both wheel counts
(`barcode_sensor_position()` in `subsystem3/barcode_decode.h`). Set
`ROBOT_BARCODE_SENSOR_OFFSET_MM` in `robot_config.h`: the sideways distance from
the midpoint between the wheels, positive toward the GP16/GP17 encoder's wheel.
It is scaled by the effective track width (`MOTOR_TRACK_WIDTH_MM` ×
`MOTOR_TURN_SCALE_PERMILLE`), so calibrating the turn scale also sharpens this.
At boot the serial log prints `BARCODE: GP28 offset … mm`. The ADC stream uses
the same position, so new exports replay identically. Recordings made before
this change are wheel-sum (offset 0).

`test_offset_sensor_steering` simulates a 50 mm offset with a ±6° weave every
~85 mm. With the wheel sum alone, 67 of 208 reads succeed; compensated, 208/208.
The grey stretches in those exports, where gaps never reach white, also suggest
GP28 drifting sideways onto the card's edge or caption. Keep the bars tall
enough to cover that sideways swing.

### One stretched bar, anywhere in the frame

Next live P pass (`fixtures/p_stretched_star_gp28.inc`, offset still 0): all
29 runs match forward `*P*` except the opening star's second wide bar, which
measured 168 units against 82–97 for the other wide bars. The retry that drops
one abnormally long wide bar from the width fit used to run only for payload
bars, and only at ≥ 2× the next-longest bar. It now runs for any bar at ≥ 1.5×,
stars included. That is safe because every Code 39 character has exactly 3
wide elements of 9: relabelling one bar can't produce a different valid frame,
and `bd_fit_edges` still requires every one of the 29 runs to classify
clearly. `test_one_stretched_bar_any_position` checks all letters, both
directions and every bar position. A stretched wide bar is always recovered,
and a narrow bar stretched to look wide never gives a wrong letter.

### GP28 moving back during a steering correction

Third live P export (`barcode-capture(2).json`, offset still 0). It cannot
decode, for two reasons:
1. The robot **started with GP28 on the card**. The stream begins at position 0
   reading dark for ~1 s, so the opening star and its white margin were never
   scanned. Start with GP28 over at least ~2 cm of plain paper.
2. Between the payload and the stop star, summed wheel speed jumps ~50% (a
   steering correction). The stop star's first half appears twice: smeared
   into a 130-unit fake bar, then again cleanly. GP28, beside the slower
   wheel, moved back over bars it had already read.

With an offset configured, the decoder now tracks GP28 through turns, wheels
reversing included. A retreat of up to `BARCODE_REVISIT_MAX` (~30 mm) is
skipped until GP28 passes its high-water mark again, instead of losing the
scan. With offset 0 the old rule stands: any wheel reversing breaks the scan.
In `test_offset_sensor_steering`, ±3.4° bang-bang corrections every ~10 mm
read 0/104 with the wheel sum and 104/104 tracked.

### A paper speck counted as a bar

Fourth live P export (`barcode-capture(3).json`, backward pass). The 4 ms
export replays as P, but the robot's own 2 ms bar reports list 16 bars. The
extra one, at 5466–5477, peaked at 53 (5% of black) inside a wide white gap,
just over the fixed `BARCODE_PEAK_MIN` of 50. Every real bar peaked above 770.
Without it the robot's 15 bars fit backward P; with it no window fits. A bar
must now also reach 1/`BARCODE_PEAK_FRACTION` (1/8) of the darkest bar already
in the window, so the floor follows each card's own contrast. The faintest
real narrow bars in the tests are ~17% of their wide neighbours.
`test_faint_speck_in_gap` replays the robot's bars and puts a ~7% speck in a
wide gap of every letter: 0/52 before, 52/52 after. This pass fitted with an
RMS error of 356 per mille, near the 375 borderline limit, because narrow bars
ranged 17–72 units. That spread is the steering error that
`ROBOT_BARCODE_SENSOR_OFFSET_MM` removes.

### Recorded P card: edge-fit rejection, not a merged gap

The Pico reported all 15 bars of the backward `*P*` pass. The separate tape
started 2390 summed wheel counts after the last card bar ended. The measured
edge-fit RMS was 0.363 narrow widths (ordinary limit 0.350); peak heights
also overlapped. The cropped 4 ms ADC replay is `testing/integration/fixtures/p_card_gp28.inc`.
Only if the existing fits fail, a complete template with RMS ≤ 0.375 may now
qualify: in **each** character every wide bar must be ≥1.5× its widest narrow
bar, and the smallest wide gap must be ≥1.25× the largest narrow gap across
the **whole** frame. Both quiet margins still apply. No peak, segmentation,
normal fit, or quiet-margin constants were changed.

**Historical notes below describe earlier decoder/debug builds, not the
current telemetry format.** In particular, the old serial width labels and
`BARCODE: Code39 TEXT` reports are no longer emitted by live acquisition.
The current default build warns `S5_BENCH=1`: verify pins before flashing.

The active implementation is in top-level `app_program/`, not the separate
`embproject/` copy. Run from the repository root:

```sh
bash tools/test_robot.sh
bash tools/vscode/build.sh NET=lwip MQTT=1
```

The image is `build_make/mtk3pico_smp1_usb_cdc_wifi_lwip_mqtt.uf2` (also copied
to `build_make/mtk3pico_smp1_usb_cdc_wifi.uf2` by the build script). The verified
current sensitive-scan build (including the earlier decoder fixes) is additionally saved as
`build_make/robot_barcode_debug_v6_sensitive_scan.uf2`. Before
flashing, audit the existing `S5_BENCH` pin selection; bench pins may not match
the team robot. Obstacle stopping is currently bypassed in `robot_config.h`.
Test with wheels lifted. Pin maps and motor direction are unchanged; v6 reduces
cruise to 12% PWM. Stop if either motor stalls or cannot start reliably under load.

On boot, the serial monitor must show:

```text
FIRMWARE: ROOT barcode-debug-v6 sensitive-scan built ... debug=1 sample=2 ms
DRIVE: slow profile cruise=12 steer_trim=12 sharp=24 boost=2 (PWM percent)
TIMER: tick_cycles=12 expected=12 running=1 (1 us/tick)
```

Reopening the serial monitor alone does not reboot the robot. Reset after
opening it to capture the banner. Even if you miss boot, `BC: t=... GP28 raw=...`
status records should appear every 500 ms without moving the sensor.

## Hardware timer fix (v2)

Kernel SysTick and the RP2040 TIMER use different clocks. This kernel does not
run the SDK's normal tick-generator initialisation, so a cold boot could leave
WATCHDOG_TICK.CYCLES=0 (512 reference clocks/tick). At 12 MHz this made TIMER
counts advance about 42.7 times too slowly while kernel millisecond delays still
looked correct. Barcode widths, ultrasonic measurements and microsecond trigger
pulses were therefore wrong. For example, the reported 1.7 ms barcode gaps were
actually roughly 75 ms, shorter than a 5 ms acquisition period only on paper.

`startup_clock()` now explicitly sets the tick generator to 12 cycles after
selecting the 12 MHz reference, and waits for RUNNING. This does not enable the
watchdog reset countdown, reset TIMER or weaken barcode/ultrasonic validation.
The captured `*A*` scan is a regression test: its original mislabeled widths are
rejected, but correcting the units decodes A with the existing rules. Hardware
verification still requires flashing the current build and checking the timer
startup line and 500 ms status cadence after a full power cycle.

## Leading white-margin fix (v3)

The two-second no-edge timeout previously reset even while waiting on healthy
white. That forgot the beginning of a genuine quiet zone: a ~2.975 s white
margin became ~0.975 s, incorrectly failing the ten-narrow-width requirement.
The reader then found `char=A` but could not accept it without the rejected '*'.

Idle white now retains its actual start time. A timed-out partial frame is still
discarded, but its continuously observed white interval is retained as the next
leading margin. Sample gaps above 20 ms still invalidate continuity, and stuck
black still times out. The quiet-zone requirement itself is not relaxed.
Replaying the latest captured scan now produces A with exactly one accepted
start marker and no quiet-zone rejection. Both captured A scans are host tests.
After crossing the final bar, keep white under GP28 for at least ten narrow
widths (about 1.3 s for that latest scan) so the trailing margin can complete.

## Bar/space width-bias correction (v4)

The next captured A scan showed a preserved 5.1 s white margin, but narrow black
bars measured 150–205 ms while narrow white spaces measured only 60–70 ms. The
start marker had the correct wide/narrow pattern but failed the common-width
bands. Optical footprint and hysteresis can add a nearly fixed duration to black
runs and subtract it from neighbouring white runs.

The decoder now estimates that offset from narrow black AND white runs, bounds
its magnitude to half a narrow width, subtracts it from black widths and adds it
to white widths. All nine corrected widths must still satisfy the existing
narrow/wide bands. Exactly three separated wide runs and an exact Code 39
alphabet pattern are required; the correction cannot reorder run rankings or
turn an unknown pattern into a character. Start/stop markers, quiet margins,
sampling-gap checks and payload limits remain mandatory. Previously accepted
raw fits remain supported. No character is hardcoded.

Serial status/events now show `bias=... us`; positive bias means black runs
measured longer than white. Edge logs retain the original measured duration,
but SHORT/LONG classification uses the latest fitted offset. The new captured
A replay, all alphabet symbols with positive/negative bias, a framed F and
invalid-pattern/excessive-bias tests pass on the host. Optics and variable speed
still need validation on the robot; greatly enlarging printed gaps can be
necessary if the sensor cannot resolve them at all.

## Slow drive and faster sampling (v5)

| Setting | Before | v5 |
|---|---:|---:|
| Straight cruise duty | 18% | 14% |
| Proportional steering trim coefficient | 20 | 16 |
| Sharp-turn outer duty | 40% | 30% |
| Sharp-turn boost / maximum outer duty | +5 / 45% | +3 / 33% |
| Shared IR/barcode sampling period | 5 ms (200 Hz) | 2 ms (500 Hz nominal) |
| Motor control period | 10 ms | 10 ms (unchanged) |

The same task still owns all three ADC channels; GP26/27 are also sampled more
frequently, but motor policy and its 10 ms update period are unchanged. The 1 ms
kernel tick adds a tick to relative delays, so 2 ms is the practical minimum of
this existing task-delay loop; setting its period to 1 ms alone would not
provide a reliable 1 kHz sampler. No busy-spin, new IRQ or DMA owner was added.

Actual acquisition gaps remain visible in `gap_max`, and `samples` should be
roughly 250 per 500 ms status window under light load. USB/WiFi startup or other
preemption can still create gaps; the decoder continues to reject gaps above
20 ms. Status and serial drain rates are unchanged, not increased to 500 Hz.
Captured scans and rejection/framing tests run at both the new 2 ms cadence and
the previous 5 ms cadence. Lower PWM duty is not a calibrated cm/s speed change.
If either motor cannot start reliably under load at 14%, stop and retune duty.

## Slower and more sensitive GP28 classification (v6)

Cruise duty is now 12% (was 14%), proportional trim is 12 (was 16), and the sharp
outer wheel is 24% with a +2 boost (maximum 26%, previously 33%). Sampling stays
at the verified nominal 2 ms / 500 Hz; the motor control period remains 10 ms.

GP28's normalised black-entry threshold is now 550 (was 600), and white-entry
is 500 (was 400). With white=210 and black=3300 this corresponds to approximately
1910 ADC to enter BLACK and 1755 ADC to return to WHITE, instead of 2064/1446.
Integer normalisation introduces a few ADC counts of rounding. The reduced
hysteresis band detects weaker dark bars and releases black earlier in light
gaps. Serial calibration output now reports the configured normalised levels
and approximate ADC thresholds instead of hardcoded 600/400 values.

This does not change GP26/GP27 steering detection, ADC bit depth, optical
footprint or Code 39 pattern/framing checks. A narrower hysteresis band can
produce more transitions on noisy edges; monitor the edge logs rather than
assuming it guarantees a correct letter. The pure sensor classifier is tested
at threshold boundaries, on the observed weak 1964-ADC peak, on blurred white
gaps, with white-surface noise and with inverted ADC polarity.

## What to capture

- Status: raw GP28 ADC, window min/max, normalised level (0 white / 1000 black),
  latched colour, ADC/calibration health, edge count, sample/error counts and
  maximum sampling gap. Invalid ADC samples are excluded from min/max.
- Calibration: actual white/black values and hysteresis thresholds. Presets now
  share GP26's calibration: white 210, black 3300; GP28 switches to black at
  approximately 1910 and back to white near 1755 (levels 550/500). Ignore
  raw/level/colour when ADC fails or decoding is off.
- Every software transition: ended bar or space duration, transition ADC value,
  bias-adjusted SHORT/LONG/TOO_FAST/UNKNOWN classification. UNKNOWN with narrow=0 is normal
  before a valid symbol establishes timing. Pulses between samples are invisible.
- Decoder events: start marker, accepted characters and partial text, stop marker,
  complete text, and explicit rejection/reset reasons. No-edge resets apply to
  stuck black or incomplete frames, not healthy idle white.
- Queue overflow: debug records can be dropped rather than blocking sampling;
  a visible counter reports this. The logger drains up to 8 records per 100 ms.

GP28 decodes forward basic Code 39 `*TEXT*` with quiet zones of at least ten
narrow widths before/after. It rejects average narrow widths below 15 ms and
sampling gaps above 20 ms. Start with large bars and a slow, steady scan.
`BARCODE: Code39 TEXT` is serial output; existing MQTT numeric barcode events
carry the payload length, not the text. No barcode-directed motion is implemented.

Set `ROBOT_BARCODE_DEBUG=0` in `app_program/robot_config.h` for quiet operation;
decoding remains active. GP26/27 steering detection and motor controller logic
are unchanged; GP28 thresholds and motor duty settings are retuned as above.
IR acquisition targets 2 ms; the motor control period remains 10 ms.
