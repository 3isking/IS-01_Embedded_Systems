# Robot health dashboard

Live web page for the robot's vitals, fed by the MQTT telemetry the firmware
already publishes. Read-only: it never sends anything to the robot.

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
| `--username U --password P` | broker with authentication |
| `--http-host 0.0.0.0` | let other devices on the network open the page |
| `--http-port N` | page port (default 8080) |

## The robot must be able to reach the broker

- `MQTT_BROKER_IP` in `config/wifi_secrets.h` must be the laptop's IP address on
  the shared network. It changes when the network does: check with `ipconfig`.
- Mosquitto 2.x only listens on localhost by default. `mosquitto.conf` needs:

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
| `robot/IS01/barcode` | decoded text from older firmware | legacy Restarts & link tile, Events |

Reboots are counted when the robot's uptime clock jumps backwards, so only
reboots that happen while the dashboard is running are seen.

## Raw barcode capture and guessing

GP28 still uses calibrated black/white hysteresis, but the live firmware no
longer guesses narrow/wide or characters. It keeps a 384-entry run ring and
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
speed, noise and missed edges can still produce wrong guesses. No barcode
result is sent back to the robot or used for navigation.

```sh
bash tools/test_barcode.sh
python3 tools/dashboard/dashboard.py --demo
```

Demo data includes alternating forward/backward capital-letter frames.
Build firmware with `bash tools/vscode/build.sh NET=lwip MQTT=1`. Check the
existing `S5_BENCH` pin configuration before flashing; bench pins are not the
robot pinout.
