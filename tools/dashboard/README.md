# Robot health dashboard

Live web page for the robot's vitals, fed by the MQTT telemetry the firmware
already publishes. **Display only:** the dashboard subscribes and never
publishes, its web server accepts no POST, and the robot subscribes to
nothing, so no page or script can change what the robot does. Barcodes are
decoded on the robot; it reads and acts on them with no dashboard running.

```
robot (Pico W) --WiFi--> Mosquitto on the laptop <-- dashboard.py --> browser
```

## Run

```
python tools/dashboard/dashboard.py
```

Open <http://localhost:8080>. Python standard library only; no internet needed.

| Option | Use |
|---|---|
| `--demo` | fake robot data, no broker needed (to see the page) |
| `--broker HOST --port N` | broker on another machine (default `127.0.0.1:1883`) |
| `--username U --password P` | broker login; `DASHBOARD_MQTT_PASSWORD` can supply the password instead |
| `--http-host 0.0.0.0` | let other devices on the network open the page |
| `--http-port N` | page port (default 8080) |

## Barcode instruction cards

The **Barcode junction instructions** card reads `config/barcode_routes.def`,
the same settings compiled into the firmware. Change `ROBOT_JUNCTION_DEFAULT(...)`
for the no-card action, and add, edit or remove `ROBOT_BARCODE_ROUTE(...)` rows
for individual letters. Simulate a junction without a scan to preview the default.
Pick a character, click **Simulate
scan**, then **Simulate next junction** to preview the one-shot action. The
simulation runs in the browser only: no broker is needed and nothing reaches the
robot. Refresh after editing the map; rebuild and flash the Pico before testing
the new mapping on hardware.

For a track test, click **Print test barcode** and print at 100%. Keep the white
margins. Lay it flat in GP28's path (not over the steering sensors' tracks),
with the scan arrow pointing toward the junction and room for the scan to
complete before GP26/GP27 reach the crossing. The live status shows the Pico's
last decoded character and whether the route is waiting, executing, complete,
or aborted.

Firmware status JSON includes `route: [last, character, action, stage]`:
characters are ASCII values (`0` means none); actions `0–4` are none, left,
right, around, forward. Stages `0–7` are idle, waiting, entering, settling
before turn, turning, settling after turn, done, and aborted. See
[robot setup](../../docs/ROBOT_INTEGRATION.md#barcode-junction-instructions).

## The robot must be able to reach the broker

- `MQTT_BROKER_IP` in `config/wifi_secrets.h` must be the broker machine's IP
  address reachable from the Pico on your network.
- Mosquitto 2.x only listens on localhost by default. On an isolated bench
  network:

  ```
  listener 1883 0.0.0.0
  allow_anonymous true
  ```

  then restart the Mosquitto service. Windows Firewall must allow inbound 1883.
  The robot only publishes, so a broker login is optional. On a shared network,
  use `allow_anonymous false` with a password file, and give the robot write
  access to `robot/IS01/#` (and its `MQTT_TOPIC` heartbeat) only.

The "Broker" pill shows the dashboard's own connection to Mosquitto; the
"Robot" pill turns red when no status packet has arrived for 2 s.

## What it reads

| Topic | Content | Shown as |
|---|---|---|
| `robot/IS01/telemetry` | status JSON, 5 per second | mode, faults, tiles, charts, route status |
| `robot/IS01/event` | mode changes, obstacle decisions | Events |
| `robot/IS01/log` | serial log text | Serial log; `RESTART:`/`MOTOR:`/`ENCODER:`/`BYPASS:`/`DECISION:` lines also go to Events; `ODO:` lines give the encoder glitch counts |
| `robot/IS01/barcode/decoder` | the robot's decoded letters and the bars it found (JSON) | decoded-letter card, Events, bars shaded on the ADC trace |
| `robot/IS01/barcode/adc` | raw GP28 ADC samples, 250 Hz (JSON, hex) | darkness trace |
| `robot/IS01/barcode/raw` | fixed-threshold black/white durations (JSON) | timing strip, raw ring |

Reboots are counted when the robot's uptime clock jumps backwards, so only
reboots that happen while the dashboard is running are seen.

## Barcodes are decoded on the robot

`app_program/subsystem3/barcode_decode.h`, called from the 2 ms line task in
`line_sensors.c`, reads GP28 itself, in integer arithmetic only.

- Samples go onto a wheel-encoder distance grid (~0.1 mm cells). At low duty the
  robot moves stop-go, and a pause over a bar would stretch it in time; in
  distance a pause adds nothing. Up to four counts of backlash are tolerated
  against the wheels' and centre's forward high-water marks; returning to a
  previously reached position is not counted as extra travel.
- The trace is normalised with GP28's calibration (0 white, 1000 black) and
  smoothed. A bar is any darkness peak that rises above white by 5% and by more
  than the measured noise (`swing`, 30–150 of 1000), however faint. The IR spot
  is wider than a narrow bar, so narrow bars only reach about half of black.
- A dark gap between nearby bars need not return to white. Above 75% darkness,
  the decoder uses a shorter filter at local dips and requires a drop of at
  least 14% of the calibration span and twice the noise swing, followed by a
  rise of at least one swing. The dashed raw timing thresholds are separate.
- Each bar is measured between its edges: where the trace crosses halfway
  between the bar's own peak and the valley on each side.
- 15 bars, with a white margin of 3 narrow widths before and after, are fitted
  to every `*A*`..`*Z*` template in both directions. Two fits are tried:
  - Edge widths: rejected above 35% RMS error of the narrow width, outside a
    wide/narrow ratio of 1.7–4, or with an edge bias over half a narrow width.
    For thin-looking ink, a negative bias of up to 80% is allowed on the full
    frame only if *every* wide bar is at least 1.5× the widest narrow bar and
    *every* wide gap is at least 1.1× the widest narrow gap.
  - Peak heights: the wide bars must be 1.3× taller than the narrow ones, then
    centre-to-centre distances are fitted, rejected above 50%.
- If both fits fail and exactly one payload bar is at least twice as long as
  the next longest bar, the edge fitter can estimate widths from the other
  28 runs. It accepts only a unique full pattern: all 29 runs must clearly
  classify (including both stars), the stretched bar must be wide and no more
  than 3× its predicted width, and both quiet margins are still required. For
  this retry the reported edge RMS is over the 28 fitted runs.
- A decoded letter goes straight to the junction route logic (subsystem 2) and
  to the serial log, for example
  `BARCODE: *R* read forward, edge fit, error 0.120 narrow; narrow 1279 um, wide 3199 um`.

The robot then publishes what it found on `robot/IS01/barcode/decoder`:

```json
{"v":1,"stream":0,"seq":42,"lost":0,"swing":30,"bars":[[81234,81272,563]],
 "frame":{"seq":3,"char":"R","dir":1,"fit":"edges","err":120,
          "narrow16":600,"wide16":1500,"start":80410,"end":82050}}
```

- `bars`: up to 8 bars found since the last message, as `[start, end, peak]`.
  `start`/`end` are wheel positions (left + right encoder counts, ~0.034 mm per
  unit, the same units as the ADC stream's `p0`/`dp`). `peak` is darkness,
  0–1000 of calibrated black.
- `seq`: index of the first bar. `lost`: bars never sent because the robot's
  report buffer overflowed. `stream` changes when the decoder restarts.
- `frame` (only when a letter was read): `dir` is 1 forward, -1 backward; `fit`
  is `edges` or `peaks`; `err` is the RMS error per mille of the narrow width;
  `narrow16`/`wide16` are the fitted widths in 1/16 position unit; `start`/`end`
  span the card.
- A message goes out at once on a frame, when 6 bars are waiting, or 250 ms
  after the first unsent bar. Formatting happens in the low-priority telemetry
  task; the network task publishes up to 2 per 200 ms tick.

The **Barcode · decoded on the robot** card shows the newest letter, how it was
read (direction, fit, error, narrow and wide widths) and the earlier ones. The
**Barcode · raw GP28 ADC trace** card draws the darkness trace and shades the
bars the robot found, placed by wheel position; hover a bar for its width and
peak. Bars can be placed only while every sample in the trace has a valid
encoder position.

For a missed read, click **Download recent scan data** on the GP28 trace just
after the pass. `barcode-capture.json` contains the last 256 ADC/decoder MQTT
packets (topic, receive time and original JSON payload), including wheel
positions and any bars/letters the Pico reported. This rolling capture is in
laptop memory only; restarting the dashboard clears it.

## Raw streams (display only)

### Fixed-threshold timings

GP28 also runs calibrated black/white hysteresis (enter black at 0.55, leave
at 0.50), for comparison with the decoder. It keeps a 384-entry run ring and
hands off up to 12 durations per batch, normally every 200 ms. Acquisition
never waits for WiFi, JSON formatting or serial output. Only **completed** runs
are transmitted: the current colour's duration is unknown until the next edge.
The first partial run after startup/ADC failure/a sampling gap above 20 ms is
discarded. Narrow bars that only reach about half of black show up as slivers
or not at all, which is why the decoder works on the ADC samples instead.

Example on `robot/IS01/barcode/raw`:

```json
{"v":1,"stream":0,"seq":0,"dropped":0,"t_us":150000,"black":5,"us":[24000,60000,24000]}
```

- `us`: measured run durations in microseconds, oldest first, not width classes.
- Bit `i` of `black` is 1 for a black run and 0 for a white run at `us[i]`.
- `seq`: index of the first completed run in this batch (32-bit wrapping).
- `stream`: continuity epoch; changes after ADC failure or a sampling gap.
- `dropped`: cumulative ring runs discarded by overflow/discontinuities.
- `t_us`: latest acquisition sample time when the batch was copied, **not**
  individual run-end timestamps. It wraps with the RP2040 microsecond timer.

MQTT uses QoS 0: delivery is not guaranteed. Queue backpressure retains a batch
for retry; eventual capture-ring overflow is counted. The dashboard clears its
history on epoch/sequence/drop-count/colour discontinuities. A late browser gets
the server's current reassembled ring.

### Raw ADC samples

`app_program/subsystem3/barcode_adc.h` averages pairs of 2 ms samples (250 Hz)
and sends them in batches of 40 (160 ms), each sample with its wheel-encoder
position.

- The robot queues up to 20 s of batches, so a scan made while WiFi is still
  joining (about 16 s after boot) is sent once MQTT connects.
- Up to 3 packets go out per 200 ms tick until the backlog is cleared.
- `ROBOT_BARCODE_ADC_STREAM=0` in `robot_config.h` turns the stream off. The
  decoder does not need it: it reads the same samples on the robot.

```json
{"v":2,"stream":0,"seq":5000,"dropped":0,"t_us":150000,"tick_us":50,"w":210,"b":3300,
 "p0":81234,"pv":1,"raw":"0d20d40d3…","dt":"005050…","dp":"000305…"}
```

- `raw`: 3 hex digits per averaged 12-bit sample, oldest first.
- `dt`: 2 hex digits per sample, time since the previous sample in `tick_us`
  units (`dt[0]` is 00). A step over 255 ticks starts a new batch.
- `p0`: encoder position of the first sample (signed).
- `dp`: 2 hex digits per sample, a signed byte (two's complement) giving the
  change of position since the previous sample (`dp[0]` is 00). A step beyond
  ±127 starts a new batch.
- `pv`: 1 if every encoder read in the batch was valid. Version 1 packets, from
  older firmware, have no position fields: the trace is drawn, but the robot's
  bars cannot be placed on it.
- `t_us`: time of the first sample. `seq`: index of the first sample.
- `stream` changes after an ADC failure or a sampling gap over 20 ms.
  `dropped`: samples lost because the 20 s robot-side queue was full. The
  oldest batches are kept and newer ones are dropped.
- `w`/`b`: GP28 calibration. The trace is drawn on it (0 white, 1 black), the
  same scale as the decoder's bar peaks.

Any sequence, stream or drop discontinuity restarts the trace.

## Test

```sh
bash tools/test_barcode.sh
python3 tools/dashboard/dashboard.py --demo
```

`test_barcode_decode.c` checks the robot's decoder: weak, faint and uneven
bars, stop-go motion, both directions, margins and gaps.
`test_dashboard_decoder.py` runs the dashboard's MQTT client against a fake
broker and fails if it ever sends anything but CONNECT, SUBSCRIBE or PINGREQ.
It also checks that the web server refuses POST.

The demo's pretend robot crosses alternating forward/backward capital-letter
cards, moving stop-go, and publishes the decoder messages the robot would.
Build firmware with `bash tools/vscode/build.sh NET=lwip MQTT=1`. Check the
existing `S5_BENCH` pin configuration before flashing; bench pins are not the
robot pinout.
