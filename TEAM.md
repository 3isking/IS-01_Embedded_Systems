# Team and subsystems

Integrated RoboCar firmware (branch `RobotIntegration`). The template
examples were replaced; see `docs/ROBOT_INTEGRATION.md` for bring-up steps.

Fill this in at the start of the project and keep it up to date. It is the
single place that says **who owns what**, so that five people can work in
one firmware image without clashing over pins, priorities, or kernel objects.

A **subsystem** is one student's part of the product, with its own folder.
It may contain several tasks and own several peripherals (see section 3).

Rule: **only the owner edits a subsystem's folders.** To change another
subsystem, ask its owner or open a pull request for them to review.

## 1. Members and subsystems

| # | Subsystem (what it does) | Student ID | GitHub username | Code | Tests |
|---|---|---|---|---|---|
| 1 | WiFi/MQTT telemetry (outbound only) | 2500299 | | `app_program/subsystem1/` | `testing/subsystem1/` |
| 2 | Motor control, sole PWM writer, robot state machine | 2502841 | | `app_program/subsystem2/` | `testing/subsystem2/` |
| 3 | Line following, 3 IR sensors (barcode decoding not yet implemented) | 2500239 | | `app_program/subsystem3/` | `testing/subsystem3/` |
| 4 | LSM303D terrain/hump measurement (invalid until encoders) | 2500309 | | `app_program/subsystem4/` | `testing/subsystem4/` |
| 5 | HC-SR04 obstacle detection (scan/bypass not yet implemented) | 2500338 | | `app_program/subsystem5/` | `testing/subsystem5/` |
| — | Shared RobotState + motion policy | all | | `app_program/robot_*.{c,h}` | `testing/integration/` |

Shared files (`app_program/app_main.c`, `app_program/app.h`, this file)
are changed only by agreement of the team. The exception is claiming an empty
row in this file (a pin, a peripheral, an interface ID), which anyone may do
(section 2).

## 2. Pins

One owner per pin. Claim a pin here **before** you wire or code it.

**Why:** two subsystems using the same pin is one of the most common and
hardest-to-find mistakes in a team project. The code builds without any
error, but the hardware misbehaves. Each subsystem can pass its own tests
and then fail once they are combined, and two outputs driving the same pin
against each other can damage it. Writing the claim down first means a clash
is spotted when someone edits this table, not hours later on the bench.

**No instructor check needed.** The team keeps this table itself. You do not
need the instructor, or the rest of the team, to check or approve a claim:
if the row is empty, fill it in and commit. If two people claim the same
pin, they agree between themselves who moves. Only the *reserved* rows are
fixed.

| Pin | Owner | Used for |
|---|---|---|
| GP23, GP24, GP25, GP29 | *reserved* | Pico W radio |
| GP0 | | (taken whenever the team builds with `CRASH_REPORT=1`) |
| GP1 | | (taken whenever the team builds with `CRASH_REPORT=1`) |
| GP2 | S4 | LSM303D SDA, I2C1 |
| GP3 | S4 | LSM303D SCL, I2C1 |
| GP4 | S2 | left encoder A — x4 capture, shared core-0 GPIO IRQ |
| GP5 | S2 | left encoder B — x4 capture, shared core-0 GPIO IRQ |
| GP6 | S5 | HC-SR04 Trig |
| GP7 | S5 | HC-SR04 Echo — **via 10k/15k divider, never 5 V direct** |
| GP8 | S2 | left motor M1A (PWM 4A) |
| GP9 | S2 | left motor M1B (PWM 4B) |
| GP10 | S2 | right motor M2A (PWM 5A) |
| GP11 | S2 | right motor M2B (PWM 5B) |
| GP12 | | |
| GP13 | | |
| GP14 | | |
| GP15 | S5 | *reserved:* SG90 servo (PWM 7B, not implemented) |
| GP16 | S2 | right encoder A — x4 capture, shared core-0 GPIO IRQ |
| GP17 | S2 | right encoder B — x4 capture, shared core-0 GPIO IRQ |
| GP18 | | |
| GP19 | S4 | *reserved:* IMU INT1/DRDY — leave unconnected |
| GP20 | S3 | onboard user button: line calibration (WHITE, then BLACK) |
| GP21 | S2 | active-low fault acknowledgement: release, hold 1 s while fault-stopped; full reboot, normal startup may re-arm |
| GP22 | | (Robo Pico buzzer; unused, beep disabled) |
| GP26 | S3 | left IR (ADC0) |
| GP27 | S3 | centre IR (ADC1) |
| GP28 | S3 | right IR / barcode (ADC2) — **open the VBAT-sense link first** |

## 3. Peripherals

**Subsystems, tasks and peripherals are three different things:**

| Term | What it is | Example |
|---|---|---|
| **Subsystem** | one student's part of the product, one folder | "environment sensing", "motor control", "user interface" |
| **Task** | one thread of execution. A subsystem may have **as many tasks as it needs** | a sampling task and a filtering task, both in "environment sensing" |
| **Peripheral** | one hardware block on the RP2040 | I2C0, UART1, the ADC |

A driver is **not** a subsystem. It is code *inside* the subsystem that
needs that hardware: the "environment sensing" subsystem contains the I2C
sensor code, and owns I2C0. Write it as `drv_<name>.c` / `drv_<name>.h` in
that subsystem's folder, never under `device/`, and call it only from the
peripheral's owning task. The kernel's own drivers in `device/` (serial,
I2C, ADC) may be used instead; switching one on in `config/config_device.h`
changes shared configuration, so record it in the table below first.

**The rule: each peripheral is driven by exactly one task, its *owning
task*.** That task can be in any subsystem, and one subsystem may own
several peripherals (one owning task each, or one task owning all of them).
Every other task, in the same subsystem or another one, asks the owning task
through a kernel object (section 5) and never touches that peripheral itself.

*Why:* this port runs tasks on both cores at the same time. If two tasks
drive the same I2C or UART block at once, their transfers get mixed up, and
the drivers have no locking to stop it.

| Peripheral | Owner subsystem | Owning task | Pins |
|---|---|---|---|
| UART1 | | | |
| I2C0 | | | |
| I2C1 | S4 | `terrain_task` (local polled driver; kernel I2C stays disabled) | GP2 SDA, GP3 SCL |
| SPI0 | | | |
| SPI1 | | | |
| ADC | S3 | `line_sensors` (polled registers, no IRQ) | GP26–GP28 |
| PWM slices 4, 5 | S2 | `motor_task` (sole writer) | GP8–GP11 |
| PWM slice 7 | S5 | *reserved:* servo | GP15 |
| SIO GPIO | S5 | `us_task` | GP6, GP7 |
| WiFi radio, TCP/IP, MQTT | *kernel* | `cyw43_utk_task` (publish-only telemetry) | GP23–25, GP29 |

### WiFi and MQTT are special

The radio and the network stack belong to the kernel's built-in WiFi service
task, `cyw43_utk_task` (`lib/libwifi/sysdepend/pico_rp2040/`). **No student
task may call `cyw43_...`, lwIP or MQTT functions, not even from a
"WiFi subsystem".** The calls are not safe from any other task, on either core.

What students *can* do:

- **Read the connection state** from any task, which is always safe:
  ```c
  #include "cyw43_utk.h"
  T_CYW43_UTK_STATUS st;
  cyw43_utk_get_status(&st);   /* st.ready, st.link_status, st.ip_addr, ... */
  ```
- **Send or receive data over the network** by adding code that *runs
  inside the service task*. The MQTT client is in
  `lib/liblwip/sysdepend/pico_rp2040/mqtt_utk.c`. It publishes a heartbeat
  today. A "cloud / reporting" subsystem would add a kernel object
  (e.g. a message buffer) that application tasks fill. The MQTT code then
  reads it with `TMO_POL` (never blocking) and publishes it.
  Because this changes shared library code, **agree it with the team and
  the instructor first**, and record it as an interface in section 5.
  It needs the `NET=lwip MQTT=1` build (README section 3).

## 4. Task priorities

1 is the highest. Acquisition preempts optional USB/network/diagnostic work.
USB and WiFi remain pinned to their owning core; only their task priorities changed.
See [lightweight telemetry](docs/LIGHTWEIGHT_TELEMETRY.md) for budgets and validation.

| Subsystem | Priority band | Tasks (name – priority – core) |
|---|---|---|
| 2 | 12–13 | motor_task – 12 – core 1 (10 ms, highest application task) |
| 3 | 14–15 | line_sensors – 14 – core 0 (2 ms) |
| 5 | 16–17 | us_task – 16 – core 0 (70 ms ping) |
| 4 | 18–19 | terrain_task – 18 – any (20 ms) |
| kernel | 20–21 | USB – 20 – core 0; WiFi/lwIP/MQTT – 21 – core 0 |
| 1 | 24–25 | nav_status/JSON preparation – 24 – core 0; diagnostics – 25 – core 0 |

Order follows the report: Motor P1 > Line P2 > Obstacle P3 > Terrain P4 > WiFi.
The kernel tick is 1 ms (`CNF_TIMER_PERIOD`); timing is unmeasured on target.

Core: `TP_PRC1` = core 0, `TP_PRC2` = core 1, or "any".

## 5. Interfaces between subsystems

Every arrow between two subsystems is listed here. The **provider** creates
the kernel object and publishes its ID in its own `subsystemN.h`; the **user** only
sends to it or waits on it. Agree on the data format before coding.

| ID | From → To | Mechanism | Object ID name | Data / meaning | Agreed by |
|---|---|---|---|---|---|
| IF-R1 | S3 → RobotState | `robot_publish_line()` under Mstate (TMO_POL) | `RobotLine` | timestamped raw ADC, error −1000..1000, state | integration |
| IF-R2 | S5 → RobotState | `robot_publish_range()` + stop flag | `RobotRange` | 9-bit cm (0 bad, 511 none), state | Tribunal CR1 |
| IF-R3 | S4 → RobotState | `robot_publish_terrain()` | `TerrainTelemetry` | uint8 mm heights, validity flags | Tribunal CR1 |
| IF-R4 | S2 → RobotState | `robot_publish_motor()` | `RobotMotor` | commanded duty; odometry `measured_valid=false` | integration |
| IF-R5 | any → S2 | `robot_request_stop(cause)` event flag + `tk_wup_tsk` | stop flag | latched until local reset | Tribunal 23:08 |
| IF-R6 | RobotState → S1 | `robot_snapshot()` copied, then formatted outside lock | JSON | ≥5 Hz status + bounded events | Tribunal 05:38 |
| IF-S5-01/02 | S5 → any | event flag / getter (retained) | `flg_obstacle`, `s5_get_range` | see `subsystem5/INTERFACE.md` | Buddy 5 |

Fault byte: one bit per owner (`ROBOT_FAULT_*`), written only under Mstate.
Old template interfaces IF-01..05 were removed with the example code.

Each interface is tested by at least one integration test
(`testing/integration/TEST_LOG.md`).

## 6. Kernel object budget

Limits are set in `config/config.h`. If the team needs more, raise the
limit there.

| Object | Limit | Shared | S1 | S2 | S3 | S4 | S5 |
|---|---|---|---|---|---|---|---|
| Task | 32 | | 2 | 1 | 1 | 1 | 1 |
| Event flag | 16 | 1 (stop) | | | | | 1 (+1 if beep) |
| Mutex | 12 | 1 (Mstate) | | 1 | | | 1 |
| Message buffer | 12 | | 7 (5 telemetry + 2 diagnostic) | | | | |

(The kernel's USB and WiFi service tasks also use a few of these.)
