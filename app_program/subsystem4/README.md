# Subsystem 4: terrain sensing

Ported from `INF2004/Proj/blink`; the original project is unchanged.

| Original | Here |
|---|---|
| `terrain.c`, `terrain.h`, `terrain_config.h` | Level zeroing, tilt filtering, rise/return state machine, 1 cm reference calibration |
| `terrain_io.c`, `terrain_io.h` | Output-only adapter: publishes terrain status and queues Serial results; never reads RobotState or motor telemetry |
| `main.c` | `main.c`: kernel startup hooks and task, monotonic kernel time, task delays and `tm_printf` |
| `lsm303d.c`, `lsm303d.h` | `drv_lsm303d.c/.h`: local RP2040 I2C1 driver, no Pico SDK runtime |
| `tests/test_terrain.c` | `testing/subsystem4/test_terrain.c`: host regression tests |

The original CMake build and standalone serial example are not compiled here.
`main.c` is the entry module, but does not define a second bare-metal `main()`.
The existing `app_main.c` calls `subsystem4_init()` and `subsystem4_start()`
(declared in `app.h`); both hooks now live in this module. The start hook creates
and starts the private `terrain_task`, returning creation/start errors to the
caller and deleting the dormant task if starting fails.

In the integrated robot the task samples at 50 Hz, publishes every result
to RobotState, and never drives motors or starts fake travel. The rear wheels
stay on the floor while the front ball rises: height is derived from body tilt,
not wheel distance or integrated vertical acceleration. Positive tilt rising,
holding, falling, and returning to level completes a ramp; negative tilt is
not required. Holding the same tilt does not accumulate extra height.

## IMU-only operation (independent of movement)

The estimator API is `terrain_update(terrain, accel, now_ms)`: its only inputs
are IMU acceleration, the clock and `terrain_config.h` calibration. The task
does not read motor commands, encoder validity, speed, distance, robot drive
mode or the motor stop latch. Stopped wheels, disabled drive, missing motor
telemetry and encoder/motor faults cannot gate ramp detection or recovery.
RobotState is **output-only** for this subsystem: a failed publication does not
block calculation or the independently queued Serial result.

The obsolete motor adapter, motor telemetry argument/type and fake wheel-travel
test fixtures have been removed. IMU read errors, stale samples and dynamic
acceleration checks remain necessary; removing movement dependencies does not
make an invalid acceleration vector a valid tilt measurement. Other subsystems'
motor/obstacle safety behaviour and optional terrain-based stop policy remain
unchanged (the optional height stop is disabled by default).

## Current calibration (normal mode)

The supplied serial capture identifies an **LSM303D at 0x1d**, WHO_AM_I=0x49.
Its settled rest group is around **1.90 degrees**; the settled 1 cm ramp group
is around **9.60 degrees** (e.g. 9.52, 9.48, 9.71, 9.64, 9.67). The 2.3 cm ramp
readings **16.35, 16.57, 16.19, 16.24, 16.35** average **16.34 degrees**. The isolated
11.37-degree reading and the moving -3.98-degree sample are not used to set the
scale: handling/acceleration spikes are not stable geometric reference values.

`terrain_config.h` now contains:

- Rest/mounting offset: **190 cdeg**.
- Absolute pitch on the 1 cm ramp: **960 cdeg**.
- First relative reference: **960 - 190 = 770 cdeg (7.70 degrees) -> 10 mm**.
- Second absolute pitch: **1634 cdeg**, relative **1634 - 190 = 1444 cdeg
  (14.44 degrees) -> 23 mm**.
- `TERRAIN_USE_PRESET_BASELINE=1`: uses the recorded rest offset on the first
  healthy accelerometer sample. No stationary startup calibration is required,
  and powering on while tilted cannot redefine the ramp as level.
- `TERRAIN_RAW_DEBUG=0`: normal filtered height estimation is enabled.
- `TERRAIN_SERIAL_DEBUG=0`: all IMU raw, bus/probe and periodic debug output is
  disabled. Concise ramp results, fault transitions and unavailable-only health
  reminders still print as described below.
  Other subsystems' logging is unchanged; height still publishes to
  RobotState/MQTT (`hump.h`, `hump.peak`, `hump.max`).

At 1.90 degrees height is zero; at 9.60 degrees it is **10 mm**; at 16.34 degrees
it is **23 mm**. The empirical curve interpolates continuously in sine-of-tilt
space through these three points. One proportional sine model cannot fit both
ramps (the original 1 cm-only model would estimate ~18.6 mm for the taller one).
Recheck both physical ramps after flashing: this calibration uses supplied logs,
not independent verification across other heights/speeds. Recalibrate if the
sensor mounting or wheel/front-ball geometry changes.

## Ramp detection and maximum-height result

Normal mode detects a ramp after filtered tilt rises above the rest baseline
by 1 degree for 100 ms. It tracks the highest tilt throughout the ramp, then
completes after returning within 0.6 degrees of level for 200 ms. Nose-down
(negative) tilt is not required. Holding the front ball on top does not finish
the ramp; lower it back to floor level to get the final result.

Serial prints **one line per completed, valid ramp**, independently of the
verbose IMU debug switches, for example:

```
RAMP: detected; max height=23 mm (2.3 cm)
```

This is the maximum of **that ramp**, not the maximum over the whole run.
Remaining level does not repeat it; the next ramp starts a fresh peak. Hard-faulted,
uncalibrated and simulated measurements do not generate a height result.

The terrain task sends results to a separate eight-entry nonblocking queue;
the low-priority console task drains it about every 100 ms. Serial cannot block
sensor acquisition, and a short ramp cannot be missed by slow status polling.
Queue overflow prints an explicit dropped-result warning rather than blocking.
Existing raw/bus/probe diagnostics remain off by default.

### No result / Serial opened after a fault

Fault transitions only print once, so a Serial connection opened after the
fault could previously show `NAV faults=9` forever with no IMU explanation.
The startup marker is now `RAMP: firmware imu-only-status-v1`. While the estimator
is **CALIBRATING or INVALID only**, a compact status repeats every two seconds:

```
RAMP: unavailable state=INVALID faults=8 raw=FRESH pitch=310 cdeg rest=190+/- 60 norm=1020 mg recovery=0/1000 ms I2C=OK
```

This example is a diagnostic, not supplied measured data. It shows an available
acceleration vector but an angle outside the expected level range, so recovery
cannot finish. `pitch` is the current **absolute** sensor angle, not filtered
height tilt. `rest` is the actual baseline (or configured preset before the
first healthy sample), and tolerance is in centidegrees (100 cdeg = 1 degree).
`recovery` shows progress through the required healthy/level dwell.

- `raw=NO_DATA`: numeric pitch must be ignored; a current sample is missing,
  stale or nonfinite. Check the I2C error rather than treating zeros as level.
- `raw=FRESH` only means a finite, fresh acceleration vector is available. Its
  norm must still be 800–1200 mg before it is accepted as a gravity estimate.
- `faults` here is the **terrain fault mask**, not NAV's robot fault byte:
  1 = sensor/nonfinite read, 4 = timing, 8 = acceleration, 16 = height range.
  Fault bits remain latched until recovery, so the current angle/norm can be
  healthy while the one-second dwell is still progressing.
- If a stationary level robot is outside `rest +/- tolerance`, remeasure its
  mounting/rest offset instead of weakening fault checks or redefining a ramp
  as level. Keep the known-height relative references consistent when recalibrating.

With motor drive inhibited, leave the robot on level ground for at least five
seconds, then push across the ramp and return to level. Send the `RAMP:` lines.
These reminders use the same nonblocking queue, never read motor/snapshot data,
and stop when healthy. Set `TERRAIN_UNAVAILABLE_REPORT_MS=0` to silence them once
the cause is diagnosed; the verbose raw/XYZ/probe stream remains disabled.

### Driving over the ramp: disturbances and recovery

A short bump can make acceleration differ from gravity, so its angle must not
be counted as a height peak. With `TERRAIN_MOTION_GRACE_MS=150`, fresh samples
outside 0.8–1.2 g are rejected for a bounded interval. During that interval the
partial ramp/last good peak are retained, but height validity is cleared and
state dwell timers reset. Rejected angles never update the filter or peak.
The 150 ms cap includes the interval until the next reliable sample.

If reliable samples return within the cap, estimation resumes; a completed
affected ramp is explicitly labelled, e.g.:

```
RAMP: detected; max height=10 mm (1.0 cm) [estimate: motion samples skipped]
```

The true peak may have occurred during the rejected interval; this is an
estimate from reliable samples, not a guarantee of height accuracy while moving.
Longer disturbances still discard the partial ramp. Invalid/nonfinite sensor
reads and timing failures are hard faults immediately (no grace for I2C errors).
A concise reason is printed once per new hard-fault condition, for example:

```
RAMP: measurement invalid (sustained acceleration, faults=8 norm=1500 mg gap=20 ms I2C=OK); partial ramp discarded
```

Recovery now needs **1 s of fresh, healthy, level acceleration**, even while the
robot is driving. It does not recalibrate or change the stored rest offset.
Once recovered, Serial prints `RAMP: IMU recovered at level; ready for next ramp`.
This only resets the terrain estimator; motor/encoder/obstacle stop protections
and their reset requirements are unchanged.

## Optional raw capture (currently disabled)

Enable **both** `TERRAIN_RAW_DEBUG=1` and `TERRAIN_SERIAL_DEBUG=1` in
`terrain_config.h` for another capture. This bypasses startup calibration and
height estimation entirely. There is no motor/encoder dependency or filtering.
The low-priority console task then prints once per second:

```
IMU RAW: pitch_cdeg=... ax_mg=... ay_mg=... az_mg=... norm_mg=... faults=... age=... ms
```

`pitch_cdeg` is absolute sensor pitch, **not** level-relative. 100 cdeg = 1 degree;
1000 mg = 1 g. Send several settled lines with the robot resting on level ground,
then several with only the front ball raised onto the 1 cm ramp and rear wheels
still on the floor. Label each group REST or 1CM. These let us determine mounting
offset, tilt direction and reference scale. Motor settings are unchanged; secure
or disable drive before taking stationary readings.

Sensor read failures print `IMU RAW: NO_DATA`, not misleading zero readings.
If that appears, send the line too: raw mode cannot bypass missing I2C data.
The driver now probes both LSM303D and DLHC/LIS3DH-compatible accelerometers.
In raw mode height and zeroed-tilt validity stay clear.

### No data: read the bus diagnostics

Each raw status includes `IMU BUS:` and `IMU PROBE:` lines. Probes read register
0x0f at **0x1e, 0x1d, 0x19, 0x18**, in that order. Only a matching identity is
configured: **0x49** at 0x1d/0x1e selects LSM303D; **0x33** at 0x19/0x18 selects
DLHC/LIS3DH-compatible registers and scaling. On a GY-511/LSM303DLHC, **0x19 is
the accelerometer**, while **0x1e is the magnetometer**, not an LSM303D.

- `ADDRESS_NACK` at all addresses: check power, common GND, SDA/SCL orientation,
  connections and the actual chip/module model. This is not a calibration fault.
- `OK` with an unrecognized ID: the address responds, but this driver does not
  support that identity. Send both diagnostic lines rather than forcing a match.
- SDA/SCL should normally both read **1 while idle**. A persistent 0 suggests
  a held-low bus, short, wiring/power problem or missing pull-ups. These are
  sampled pin levels, not an oscilloscope trace.
- `TRANSFER_TIMEOUT` or a nonzero abort reason distinguishes stalled transfers
  from rejected addresses. `CONFIG_READBACK_FAILED` means configuration did not
  read back as expected. Neither failure is treated as a valid sample.
- Check external SDA/SCL pull-ups to **3.3 V** (often fitted on the breakout);
  weak RP2040 internal pull-ups may not suffice. Do not pull Pico I/O to 5 V.

Send `IMU BUS:`, `IMU PROBE:` and `IMU RAW:` lines together if data is absent.

Set both debug switches back to **0** to return to quiet, normal estimation.

## Recalibrate with known ramps

1. Disable/secure the motors. Enable raw capture as above, rebuild and flash.
2. Record several settled `pitch_cdeg` readings on level ground and with only
   the front ball on the known **10 mm** and **23 mm** ramps (rear wheels remain
   on the floor).
3. Enter representative settled values in `TERRAIN_REST_PITCH_CDEG`,
   `TERRAIN_1CM_PITCH_CDEG` and `TERRAIN_23MM_PITCH_CDEG`. Each relative reference
   subtracts the rest offset; do not use unzeroed ramp readings directly.
4. Keep `TERRAIN_USE_PRESET_BASELINE=1`, turn both debug switches off, rebuild
   and flash. Validate rest height=0, 1 cm peak=10 mm and 2.3 cm peak=23 mm in telemetry.
   To temporarily inspect normal height on Serial, enable only
   `TERRAIN_SERIAL_DEBUG=1` (leave raw mode off).
5. Alternatively, `TERRAIN_USE_PRESET_BASELINE=0` enables the old optional
   25-sample IMU-stability startup zeroing (~0.5 s). Physically hold level/still;
   the code checks pitch stability, not whether wheels are stopped. Do not start
   on the ramp in that mode. Recovery needs 1 s healthy/level in either mode.

For relative tilt `theta = absolute_pitch - 1.90 degrees`, the current curve is:

```
x = sin(max(0, theta))
x1 = sin(7.70 degrees)
x2 = sin(14.44 degrees)
height_mm = 10 * x / x1                       if x <= x1
height_mm = 10 + 13 * (x - x1) / (x2 - x1)    otherwise
```

Apply the same curve to the maximum filtered tilt to obtain ramp peak height.
The upper segment is interpolation from 10 to 23 mm, then linear extrapolation
in sine space above 23 mm. Heights above the largest reference are **not yet
validated**; add further known-height references for accuracy there.
Set `TERRAIN_SECOND_CALIBRATION_TILT_CDEG=0` to revert to the original one-point
sine model if required. The curve assumes unchanged geometry and wheels staying
on the floor. It is not a height measurement if the entire robot climbs the
ramp or is lifted.
Current height returns to zero at completion; peak height/tilt are retained.
The maximum height across completed ramps is retained separately.

`TERRAIN_TILT_VALID` (flag **8**) means zeroed, healthy tilt. `TERRAIN_VALID`
(flag **1**) additionally requires configured height calibration. If both
references are reset to zero, height stays zero **and invalid**, while tilt and
ramp detection work;
the robot's noncritical terrain fault remains set. Faults discard a partial
run; recovery requires 1 s healthy/level at the original baseline (no stop required).

Detection defaults in `terrain_config.h`: enter above 1.0 degrees for 100 ms,
return within 0.6 degrees for 200 ms (covers observed rest noise), falling detected after a 0.4 degree drop
from peak. If the 1 cm peak is too small to trigger, lower thresholds below
that peak but above measured noise. Startup zeroing (when opted in), detection,
height calculation and recovery use only IMU samples and time; none consults
motor duty, speed, distance or encoder status.

## Wiring and behavior

- Sensor SDA -> **GP2** (physical pin 4), SCL -> **GP3** (physical pin 5).
- 3.3 V-compatible breakout power -> **3V3(OUT)** (pin 36), GND -> **GND**.
  Check the breakout's supply requirements; keep all Pico I/O at 3.3 V levels.
- Preserve the breakout's I2C-mode wiring (e.g. CS high on LSM303D). LSM303D SA0
  low selects 0x1e, high selects 0x1d. LSM303DLHC acceleration is fixed at 0x19.
- Mount +X forward, +Y left, +Z up. Hold level and still during calibration.
- Detection is ID-gated and configuration readback is checked. LSM303D uses
  16-bit +/-2 g data (0.061 mg/count); DLHC-compatible uses left-aligned 12-bit
  high-resolution +/-2 g data (1 mg/count after dividing the raw word by 16).
  Both run at 50 Hz, preserve gravity and enable block data update.
- Register references: [ST DLHC driver](https://github.com/STMicroelectronics/stm32-lsm303dlhc)
  and [Pololu LSM303 driver](https://github.com/pololu/lsm303-arduino/blob/master/LSM303.cpp).
  A 0x33 ID identifies a compatible accelerometer core, not the exact breakout.
- No simulated travel or motor telemetry inputs in firmware. Ramp sensing is
  fully independent of motor/encoder validity, commanded duty, speed and distance.
- Only `terrain_task` may access this driver. Keep `DEVCNF_USE_IIC=0` so the
  kernel I2C driver cannot also own I2C1. Other pins/peripherals are untouched.
- I2C runs at 100 kHz, with a 20 ms transaction timeout and 1 s retry interval.
  Short transfers are polled with interrupts enabled. A stuck bus cannot hang
  the task indefinitely; controller reset does not guarantee recovery from a
  slave physically holding SDA low.
- Sampling targets 50 Hz, subject to scheduling; timing faults reject stale
  samples. Console pitch uses integer formatting because `tm_printf` lacks `%f`.

## Build in VS Code

Open **IS-01_Embedded_Systems** itself as the workspace folder, not `blink` or
`build_make`. Run **Terminal -> Run Build Task** or **Ctrl+Shift+B**. On macOS,
**Cmd+Shift+B** also uses the default build shortcut; Ctrl+Shift+B has been added
to this machine's VS Code user keybindings.

`.vscode/tasks.json` makes **Pico: Build** the default. It runs
`tools/vscode/build.sh` on macOS/Linux, or through WSL on Windows. The helper
uses your configured tools/SDK, or discovers the Pico extension's installs
under `~/.pico-sdk` (preferring Arm GCC `15_2_Rel1` and SDK `2.3.1`). The
Ultrasonic branch's Windows flash tasks are preserved; on macOS, copy the UF2
manually as below.

**This remains a Make-based micro T-Kernel project**, not a Pico SDK CMake
application. The extension supplies the installed tools; its CMake import,
configure and SDK project toolbar workflow is not used. Don't import/convert
this project or replace its linker/startup code with the `blink` CMake file.
Auto-CMake configuration is disabled in workspace settings.

Firmware: `build_make/mtk3pico_smp1_usb_cdc_wifi.uf2`.
Hold BOOTSEL when plugging in the board and copy this file to `RPI-RP2`.
Building does not flash automatically.

## Tests

From the repository root:

```sh
bash tools/test_terrain.sh       # host algorithm + fake-register IMU driver tests
make -C build_make -j8 TEST=1   # compile on-target tests (flash to execute)
make -C build_make -j8          # return to normal firmware
```

VS Code also offers **Test Terrain (host)** and **Pico: Build TEST=1** under
Run Task. Host tests do not validate wiring, I2C waveforms, USB output, or timing
on the board. Those still require hardware testing; see
`testing/subsystem4/TEST_LOG.md`.
