# Robot health dashboard

Live web page for the robot's vitals, fed by the MQTT telemetry the firmware
already publishes. Read-only by default; an opt-in local track test can set
one next-junction instruction.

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
| `--junction-test` | enable the manual buttons on localhost, with authenticated MQTT |
| `--http-host 0.0.0.0` | let other devices on the network open the page |
| `--http-port N` | page port (default 8080) |

## Test a barcode instruction

The **Barcode junction instructions** card reads `config/barcode_routes.def`,
the same map compiled into the firmware. Pick a character, click **Simulate
scan**, then **Simulate next junction** to preview the one-shot action. This works
with no broker and cannot move the robot. Refresh after editing the map; rebuild
and flash the Pico before testing the new mapping on hardware.

For a track test, click **Print test barcode** and print at 100%. Keep the white
margins. Lay it flat in GP28's path (not over the steering sensors' tracks),
with the scan arrow pointing toward the junction and room for the scan to
complete before GP26/GP27 reach the crossing. The live status shows the Pico's
last decoded character and whether the route is waiting, executing, complete,
or aborted. The raw timing/ADC guesses below are diagnostics only.

Firmware status JSON includes `route: [last, character, action, stage]`:
characters are ASCII values (`0` means none); actions `0–4` are none, left,
right, around, forward. Stages `0–7` are idle, waiting, entering, settling
before turn, turning, settling after turn, done, and aborted. See
[robot setup](../../docs/ROBOT_INTEGRATION.md#barcode-junction-instructions).

## Set the next junction manually

The **Set next junction** card offers **Left**, **Right**, **U-turn**,
**Forward**, and **Clear queue**. A manual choice replaces the pending
instruction (including a barcode instruction), but cannot change a turn
already in progress. It does not start, steer, or stop the motors immediately.
**Clear queue** is not an emergency stop.

1. Use a private, trusted test network. Configure your Mosquitto broker with
   `allow_anonymous false`, a password file, and an ACL. Use separate robot
   and dashboard logins; only the dashboard should be able to write the
   command topic. For example, the relevant ACL entries are:

   ```text
   user is01_robot
   topic read is01-test/IS01/junction
   topic write robot/IS01/#
   topic write mtk3smp-pico/heartbeat

   user is01_dashboard
   topic read robot/IS01/#
   topic write is01-test/IS01/junction
   ```

   The heartbeat topic must match `MQTT_TOPIC`. This firmware speaks plain MQTT,
   so do not use this listener over an untrusted network or expose it publicly.
2. Set `MQTT_USERNAME` and `MQTT_PASSWORD` for the robot in the gitignored
   `config/wifi_secrets.h` along with the broker address. Build explicitly:

   ```sh
   make -C build_make JUNCTION_TEST=1 -j8
   ```

   Check the ultrasonic pin profile before flashing
   `build_make/mtk3pico_smp1_usb_cdc_wifi_lwip_mqtt_junction_test.uf2`.
   Without a broker login the test firmware remains publish-only.
3. Stop the old dashboard. Set `DASHBOARD_MQTT_PASSWORD` to the dashboard
   account's password in your environment, then run (use your broker IP):

   ```sh
   python3 tools/dashboard/dashboard.py --broker 10.108.10.178 --username is01_dashboard --junction-test
   ```

4. Open <http://localhost:8080>. On a clear test track, wait for the Pico to be
   following a clear line, then click a button **before** the junction. The
   card waits for the Pico to confirm; an HTTP response alone is not proof
   that a move was queued. The route status labels accepted choices `Manual`.

An unconsumed manual request expires after 30 s or when the Pico detects a
broker disconnect. Obstacle/fault stops still cancel or abort the route. Use
normal firmware and omit `--junction-test` after testing to restore read-only
operation. The barcode simulations above remain usable without MQTT.

## The robot must be able to reach the broker

- `MQTT_BROKER_IP` in `config/wifi_secrets.h` must be the broker machine's IP
  address reachable from the Pico on your network.
- Mosquitto 2.x only listens on localhost by default. A telemetry-only isolated
  bench network can use the configuration below. For manual instructions,
  use the authenticated listener and ACL above instead.

  ```
  listener 1883 0.0.0.0
  allow_anonymous true
  ```

  then restart the Mosquitto service. Windows Firewall must allow inbound 1883.

The "Broker" pill shows the dashboard's own connection to Mosquitto; the
"Robot" pill turns red when no status packet has arrived for 2 s.

## What it reads

| Topic | Content | Shown as |
|---|---|---|
| `robot/IS01/telemetry` | status JSON, 5 per second | mode, faults, tiles, charts |
| `robot/IS01/event` | mode changes, obstacle decisions | Events |
| `robot/IS01/log` | serial log text | Serial log; `RESTART:`/`MOTOR:`/`ENCODER:`/`BYPASS:`/`DECISION:` lines also go to Events; `ODO:` lines give the encoder glitch counts |
| `robot/IS01/barcode/raw` | raw black/white duration batches (JSON) | timing strip, raw ring, A–Z candidate fits in both directions |
| `robot/IS01/barcode/adc` | raw GP28 ADC samples, 250 Hz (JSON, hex) | darkness trace, bars found by peak detection, A–Z fits |
| `robot/IS01/barcode` | decoded text from older firmware | legacy Restarts & link tile, Events |

Reboots are counted when the robot's uptime clock jumps backwards, so only
reboots that happen while the dashboard is running are seen.

## Raw barcode capture and guessing

For diagnostics GP28 uses calibrated black/white hysteresis, separate from
the Pico's route decoder. It keeps a 384-entry run ring and
hands off up to 12 durations per batch, normally every 200 ms. Acquisition never
waits for WiFi, JSON formatting or serial output. `ROBOT_BARCODE_DEBUG=0` does
not disable timing telemetry. Only **completed** runs are transmitted: the
current colour's duration is unknown until the next edge. The first partial
run after startup/ADC failure/a sampling gap above 20 ms is discarded.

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
for retry; eventual capture-ring overflow is counted. The dashboard clears
its history on epoch/sequence/drop-count/colour discontinuities, never fitting
across missing timings. A late browser gets the server's current reconstructed
ring rather than having to replay incomplete batches.

`tools/dashboard/barcode.py` fits A–Z Code 39 templates directly to nine-run
windows in forward and backward order. It estimates narrow/wide durations and
bounded black/white optical bias on the laptop, displaying the best five
plausible fits. It also tries full 29-run `*LETTER*` frames (including the two
inter-character gaps), which supply direction information. This is a heuristic,
not a standards-compliant validated barcode reader: it does not require quiet
zones or checksums. The framed result is retained until a new frame or a
continuity reset; the nine-run result follows the latest completed black run.

Fit error is RMS residual divided by fitted narrow width, **not a probability**.
Fits with error above 35%, wide/narrow outside 1.7–4, or optical bias over half
a narrow width are rejected. These are dashboard-only heuristic limits.
Without markers, e.g. forward Q and backward W have identical widths; both
are shown. Uniform/invalid timings may produce no candidate. Variable scan
speed, noise and missed edges can still produce wrong guesses. No dashboard
barcode result is sent back to the robot or used for navigation.

## Raw ADC stream: narrow bars the thresholds miss

The IR spot is wider than a narrow bar, so a narrow bar only ever reaches
about half of full black. On a printed `*D*` the GP28 hysteresis (enter black
at 0.55, leave at 0.50 of calibration) caught narrow bars as slivers or not at
all, so the threshold timings above lost bars and no letter fit. The robot
therefore also streams GP28's raw ADC values and the dashboard finds the bars:

- Firmware (`app_program/subsystem3/barcode_adc.h`): pairs of 2 ms samples are
  averaged (250 Hz) and sent in batches of 40 (160 ms). Every sample also
  records the wheel-encoder position: left + right counts, about 0.034 mm per
  unit.
  - The robot queues up to 20 s of batches, so a scan made while WiFi is still
    joining (about 16 s after boot) is sent once MQTT connects.
  - Up to 3 packets go out per 200 ms tick until the backlog is cleared.
  - These packets aren't limited by the 500 µs per-tick work budget: one
    status publish alone takes 1–4 ms on the robot, so the budget used to
    block about half of them.
  - `ROBOT_BARCODE_ADC_STREAM=0` in `robot_config.h` turns the stream off.
- `tools/dashboard/barcode_adc.py`: every darkness peak that rises and falls by
  more than the noise allows is a bar, however faint (down to 5% of full
  black).
  - Each bar is measured between its edges: where the trace crosses halfway
    between the bar's own peak and the valley on each side. A bar that only
    reaches 30% of black keeps its full width; area-based widths shrank such
    bars to hairlines. Spaces run from one bar's falling edge to the next
    bar's rising edge.
  - Every window is fitted two ways and the candidates merged by error. The
    edge widths go through the same A–Z fits as the threshold timings.
  - The second fit covers scans where narrow bars only peak at ~10–40% of a wide
    bar's height. There, the template's wide bars must all be at least
    `PEAK_RATIO` (1.3×) taller than its narrow ones, and the templates are
    fitted to centre-to-centre distances (rejected above `MAX_ERROR`, 0.5 RMS /
    narrow width).
- Decoding runs twice, on time and on distance travelled.
  - At low duty the robot moves stop-go. On a real `*E*` it paused about 80 ms
    on one bar and over one space. That stretched them in time and every fit
    failed, even though each bar was classified correctly.
  - For the distance decode, the trace is resampled onto a ~0.1 mm grid, so a
    pause collapses to one point.
  - In simulated stop-go scans the distance decode read all 52 letter and
    direction cases; the time decode read 7.
  - The time decode is kept for scans where the encoders don't follow the
    paper: wheels lifted, or the paper moved by hand. It's also the only decode
    when any sample in the trace lacks a valid encoder reading.
  - The card shows each axis's last framed guess.

The card draws the darkness trace with the bars found shaded and the firmware
thresholds dashed, so you can see which peaks the thresholds miss. With no
bars in view, the trace is drawn against the calibrated black level instead.

Any sequence, stream or drop discontinuity restarts the trace. The last framed
letter stays on the card until a new one is read, and is marked if it was read
before a gap or a reboot.

In the demo, narrow bars peak at about 53% of black and the scan moves
stop-go. The ADC card reads every letter on distance, while the threshold card
finds none.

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
  older firmware, have no position fields and are decoded on time only.
- `t_us`: time of the first sample. `seq`: index of the first sample.
- `stream` changes after an ADC failure or a sampling gap over 20 ms.
  `dropped`: samples lost because the 20 s robot-side queue was full. The
  oldest batches are kept and newer ones are dropped.
- `w`/`b`: GP28 calibration, used only for polarity and the threshold overlay;
  white and full-black references are taken from the trace itself.

Limits: a bar is found only if the gap beside it lightens measurably. In
simulation that holds while lone narrow bars reach about 0.5 of black; below
~0.48 two neighbouring narrow bars blur into one and no method can split them.

On the robot, a real `*E*` came through with every bar found (narrow bars peak
at 0.7–0.87). It failed only because of the pauses. The distance decode is so
far tested only in simulation.

```sh
bash tools/test_barcode.sh
python3 tools/dashboard/dashboard.py --demo
```

Demo data includes alternating forward/backward capital-letter frames.
Build firmware with `bash tools/vscode/build.sh NET=lwip MQTT=1`. Check the
existing `S5_BENCH` pin configuration before flashing; bench pins are not the
robot pinout.
