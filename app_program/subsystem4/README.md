# Subsystem 4: terrain sensing

Ported from `INF2004/Proj/blink`; the original project is unchanged.

| Original | Here |
|---|---|
| `terrain.c`, `terrain.h` | Copied unchanged: calibration, filtering, state machine, height estimation |
| `terrain_io.c`, `terrain_io.h` | Copied unchanged: fake motor telemetry and a no-op output hook |
| `main.c` | `main.c`: kernel startup hooks and task, monotonic kernel time, task delays and `tm_printf` |
| `lsm303d.c`, `lsm303d.h` | `drv_lsm303d.c/.h`: local RP2040 I2C1 driver, no Pico SDK runtime |
| `tests/test_terrain.c` | `testing/subsystem4/test_terrain.c`: host regression tests |

The original CMake build and standalone serial example are not compiled here.
`main.c` is the entry module, but does not define a second bare-metal `main()`.
The existing `app_main.c` calls `subsystem4_init()` and `subsystem4_start()`
(declared in `app.h`); both hooks now live in this module. The start hook creates
and starts the private `terrain_task`, returning creation/start errors to the
caller and deleting the dormant task if starting fails.

The task retains the original `blink/main.c` startup sequence: wait 2 seconds,
initialize terrain and simulated motor state, then retry sensor initialization,
calibrate and sample. The init hook intentionally does not delay or touch I2C,
so it cannot hold up other subsystems during the kernel's initialization phase.
Terrain runs at priority 18. The monitor template, alarm, summary buffer and
LED pause/resume behavior have been removed. S3's example consumer no longer
sends monitor messages; its sample/statistics processing remains intact.
The redundant `subsystem4.c`, `subsystem4.h` and `task_terrain.c` files have been
replaced by this single `main.c`. `subsystem4_test.c` contains terrain tests,
not the old monitor tests.

## Wiring and behavior

- LSM303D SDA -> **GP2** (physical pin 4), SCL -> **GP3** (physical pin 5).
- VIN -> **3V3(OUT)** (pin 36), GND and SA0 -> **GND**; address **0x1E**.
- Preserve the original breakout's I2C-mode wiring. This code targets **LSM303D**,
  not LSM303DLHC: check your actual chip if register reads fail.
- Mount +X forward, +Y left, +Z up. Hold level and still during calibration.
- Travel is **SIMULATED** at 100 mm/s after calibration. No real motor is driven;
  reported height is a bench demonstration, not a real odometry measurement.
- `buddy2_read_telemetry()` and `terrain_write_telemetry()` remain the original
  integration seams; the latter does not yet publish to other subsystems.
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
bash tools/test_terrain.sh       # host-only algorithm regression tests
make -C build_make -j8 TEST=1   # compile on-target tests (flash to execute)
make -C build_make -j8          # return to normal firmware
```

VS Code also offers **Test Terrain (host)** and **Pico: Build TEST=1** under
Run Task. Host tests do not validate wiring, I2C waveforms, USB output, or timing
on the board. Those still require hardware testing; see
`testing/subsystem4/TEST_LOG.md`.
