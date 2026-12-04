# moto-dynamics-fw

Stand-alone motorcycle dynamics display firmware for the **Seeed Studio XIAO RP2350**.

All inputs are onboard sensors — **no GPS, no Bluetooth, no phone**:

- **Speed**: Doppler radar module (analog IF output sampled by the ADC, *or* a digital module reporting speed over UART)
- **Attitude / g-force**: the XIAO's onboard LSM6DS3TR-C 6-axis IMU
- **Display**: SSD1306 128x64 OLED, dashboard refreshed at **10 Hz**

The firmware is hardened for a vibrating motorcycle environment: spike rejection
and filtering on the radar signal, sensor-fault monitoring, I2C bus recovery,
and a watchdog that is only fed while the main loop is actually cycling.

## Hardware

| Part | Notes |
|---|---|
| Seeed Studio XIAO RP2350 | RP2350A, 16 MB flash, onboard LSM6DS3TR-C IMU |
| SSD1306 OLED 128x64 (I2C) | address `0x3C` |
| Doppler radar | analog IF type (e.g. HB100 / RCWL-0516 IF) **or** digital UART module |

### Wiring

| XIAO pin | GPIO | Function |
|---|---|---|
| D0 / A0 | 26 | Doppler radar analog IF output (ADC input) |
| D6 | 0 | UART0 TX — to the digital radar module's RX |
| D7 | 1 | UART0 RX — to the digital radar module's TX (115200 8N1) |
| D4 | 6 | I2C1 SDA — OLED |
| D5 | 7 | I2C1 SCL — OLED |
| D13 | 17 | I2C0 SCL — onboard IMU (already wired on the board) |
| D14 | 16 | I2C0 SDA — onboard IMU (already wired on the board) |
| — | 25 | User LED (heartbeat) |

The debug console runs on **USB CDC** and additionally on UART1 (GPIO20/21).
Mount the board with the USB-C connector pointing forward; the IMU axis map
(`config/board_config.h`, `CFG_IMU_AXIS_MAP`) assumes that orientation.

Only **one** radar input is compiled in at a time — see *Build* below.

## Dashboard (what the OLED shows)

| Item | Where on the 128x64 screen |
|---|---|
| **Speed** | Large digits, left (KM/H) |
| **Lean angle (roll)** + pitch / yaw-rate | "LEAN" column, right |
| **Lateral acceleration** | "C" bar (numeric in the G line) |
| **Longitudinal acceleration** | "L" bar |
| **Combined acceleration** (gravity + linear, i.e. the vector the IMU measures): magnitude in g and its direction as the tilt from the bike's vertical (0° = straight "up", + = pushed to the right) | "G m.mm ±dd°" line, bottom |

## Build (Pico SDK, stand-alone)

Requirements: `arm-none-eabi-gcc`, CMake >= 3.20, Ninja, Python 3, and the
[Raspberry Pi Pico SDK](https://github.com/raspberrypi/pico-sdk) (tested with 2.3.1).

```sh
# Default build: analog IF radar, output in build/moto-dynamics-fw.uf2
PICO_SDK_PATH=/path/to/pico-sdk tools/build.sh

# UART radar variant, output in build-uart/moto-dynamics-fw.uf2
BUILD_DIR=build-uart PICO_SDK_PATH=/path/to/pico-sdk \
    tools/build.sh -DMDF_DOPPLER_SOURCE=uart
```

`tools/build.sh` passes extra CMake arguments through, configures with
`-DPICO_BOARD=pico2 -DPICO_PLATFORM=rp2350-arm-s` and builds with Ninja.
The `.bin`/`.uf2` flash images are generated after the link step
(`arm-none-eabi-objcopy` + `tools/make_uf2.py`).

## Flash

1. Hold **BOOTSEL** on the XIAO RP2350 and plug it into USB — it enumerates as
   a mass-storage drive (`RPI-RP2`).
2. Copy `build/moto-dynamics-fw.uf2` (or `build-uart/moto-dynamics-fw.uf2`)
   onto that drive.
3. The board reboots automatically and the dashboard starts.

## Host unit tests

The speed estimation, attitude/dynamics estimation, radar frame parsing and
rendering logic are covered by host unit tests (no hardware needed):

```sh
tools/run_tests.sh            # needs a host C compiler (cc/gcc/clang)
CC=/path/to/cc tools/run_tests.sh
```

## Zephyr RTOS port

The same firmware also runs on **Zephyr RTOS** (see `zephyr/`). It is built
and verified in CI, both variants produce `zephyr.uf2` images:

```sh
pip install west                        # plus zephyr/scripts/requirements-base.txt
west init -l .                          # this repository is the west manifest
west update                             # clones Zephyr v4.5.0 and the modules
west sdk install -t arm-zephyr-eabi     # Zephyr SDK 1.0.1 (arm toolchain + hosttools)
west build -p -b xiao_rp2350/rp2350a/m33_0 zephyr
# digital UART radar variant:
west build -p -b xiao_rp2350/rp2350a/m33_0 zephyr -- -DCONFIG_MDF_DOPPLER_SOURCE_UART=y
west flash --runner uf2       # zephyr/zephyr.uf2 via BOOTSEL
```

Requirements: Python 3.10+ (west, pyelftools, PyYAML, patool, ...), CMake and
Ninja on PATH; `west sdk install` downloads the toolchain automatically.

- Target: Zephyr v4.5.0, Seeed XIAO RP2350 (`xiao_rp2350/rp2350a/m33_0`).
- `src/core`, `src/app` and the I2C device drivers are shared between both
  OS builds; only the transport layer differs (`zephyr/src/*` implements the
  I2C bus, the UART radar and the ADC capture on top of the Zephyr APIs).
- Architecture: 1 kHz control thread (IMU FIFO → 100 Hz estimator → 10 Hz
  radar/display publication), 10 Hz display thread, and a paced 10 kHz
  sampling thread for the analog radar. The watchdog is fed only while both
  the control and the display thread keep cycling.
- The debug console is on **UART1** (GPIO20/21) in the Zephyr port.
- Known limitation (port v0.1): the analog radar front end is sampled by a
  busy-wait-paced thread instead of ADC+DMA (the Zephyr RP2350 ADC driver
  has no equivalent pacing API), which fully loads the CPU while capturing.
  A PIO/timer-triggered capture is the follow-up.
- CI (`.github/workflows/ci.yml`) builds both variants and runs the host
  unit tests on every push.

## Configuration

- `config/board_config.h` — pin map, I2C/UART/ADC setup, radar constants
  (`CFG_DOPPLER_HZ_PER_KMH` per radar band, `CFG_DOPPLER_MOUNT_ANGLE_DEG`),
  IMU axis mapping, watchdog timeout.
- `config/app_config.h` — control/display rates (100 Hz / 10 Hz), Doppler
  search band, SNR/ amplitude thresholds, radar fault timeout.

## Repository layout

```
src/
  core/    DSP (FFT/peak search) and filters
  drivers/ LSM6DS3 IMU, SSD1306 OLED, font, analog + UART Doppler front ends
  app/     speed tracker, dynamics estimator, radar parser, dashboard renderer
  hal/     I2C bus with recovery
  main.c   1 kHz main loop, watchdog, 10 Hz update orchestration
config/    board + application configuration
tests/     host unit tests (tests/test_main.c)
tools/     build.sh, run_tests.sh, make_uf2.py
```

Firmware version 0.1.0. Tested by cross-compilation (both radar variants) and
host unit tests; not yet validated on physical hardware.
