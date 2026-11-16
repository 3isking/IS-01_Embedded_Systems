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
| `robot/IS01/barcode` | decoded barcode | Restarts & link tile, Events |

Reboots are counted when the robot's uptime clock jumps backwards, so only
reboots that happen while the dashboard is running are seen.
