# moto-dynamics-fw

Stand-alone motorcycle dynamics display firmware in **Zephyr RTOS C++20** for the **Seeed Studio XIAO RP2350**.

All inputs are directly wired local sensors — **no GPS, no Bluetooth, no phone**:

- **Speed**: Doppler radar module (analog IF output sampled by the ADC, *or* a digital module reporting speed over UART)
- **Attitude / g-force**: External LSM6DS3TR-C / LSM6DS3 6-axis IMU wired on I2C0 (the XIAO RP2350 v1.0 board has no onboard IMU)
- **Display**: SSD1306 128x64 OLED, dashboard refreshed at **10 Hz**

Written without firmware-side C++ heap allocation (`new`/`delete`/`malloc`), exceptions, or RTTI (linking standard picolibc stdio), using pure virtual hardware abstractions (`II2cBus`, `IImuSensor`, `IDopplerSensor`, `IDisplay`, `IWatchdog`, `IStatusLed`) and deterministic static RTOS memory.

## Hardware & Wiring

| XIAO pin | GPIO | Function |
|---|---|---|
| D0 / A0 | 26 | Doppler radar analog IF output (ADC0) |
| D6 | 0 | UART0 TX — to digital radar RX |
| D7 | 1 | UART0 RX — to digital radar TX (115200 8N1) |
| D4 | 6 | I2C1 SDA — OLED (`0x3C`) |
| D5 | 7 | I2C1 SCL — OLED |
| D13 | 17 | I2C0 SCL (bottom pad) — external LSM6DS3TR-C / LSM6DS3 IMU |
| D14 | 16 | I2C0 SDA (bottom pad) — external LSM6DS3TR-C / LSM6DS3 IMU |
| Pads | 20/21 | UART1 debug console (`115200 8N1`, via `zephyr/app.overlay`) |
| — | 25 | User LED (0.5 Hz blink, 1 toggle/s) |

Mount the board with the USB-C connector pointing forward (`mdf::config::kImuAxisMap` in `config/board_config.hpp` assumes that orientation).

## Architecture (Object-Oriented Zephyr C++20)

Strict acyclic dependency graph (`core` & `hal` at base; `drivers` → `hal`/`core`; `app` → `core`/`hal`/`drivers` interfaces; `zephyr` → all):

- **`src/core/`**: `types.hpp` (shared value objects & geometry constants), `MonoBitmap` (hardware-agnostic row-major 1-bpp canvas), `BiquadLowPass`, `SpscRingBuffer<T, N>` (wait-free ISR-to-thread atomic ring buffer), `TripleBuffer<T>` (lock-free 3-slot latest-value mailbox), `FftProcessor<N>`, `DopplerSpectrumEstimator<N>`
- **`src/hal/interfaces.hpp`**: `II2cBus` (single-owner-thread contract, non-retrying `readBurstNoRetry()` / `writeRawNoRetry()`), `IWatchdog`, `IStatusLed`
- **`src/drivers/`**: `IImuSensor`, `IDopplerSensor`, `IDisplay`, `Lsm6ds3Imu` (LSM6DS3TR-C `0x6A` & LSM6DS3 `0x69` register-verified FIFO setup + 10-register readback check), `Ssd1306Display` (row-major to SSD1306 page packing + dirty-span flushing), `AnalogDopplerProcessor<N>`, `RadarFrameParser`
- **`src/app/`**: `ImuDecimator` (non-recursive median-of-3 spike rejection), `DynamicsEstimator`, `SpeedTracker`, `FrameBuffer`, `Font5x7`, `DashboardRenderer`, `TelemetryFormatter`, `FaultSupervisor`, `DisplaySupervisor`, `ControlCoordinator`
- **`zephyr/src/`**: `ZephyrI2cBus` (9-clock GPIO + pinctrl SDA bus recovery), `ZephyrWatchdog`, `ZephyrGpioLed`, `ZephyrAnalogDopplerSensor` (async ISR-timer-paced 10 kHz ADC capture with bounded timeout + lock-free triple-buffered processed slots), `ZephyrUartDopplerSensor` (1024-byte ISR ring buffer + UART error tracking), `ZephyrMsgQueue<T, N>`, `FanoutSnapshotPublisher`, `FirmwareRunner`, and `main.cpp` composition root

## Build & Flash (Zephyr RTOS v4.5.0)

```sh
# Analog IF radar (default)
west build -p -b xiao_rp2350/rp2350a/m33_0 zephyr

# Digital UART radar variant
west build -p -b xiao_rp2350/rp2350a/m33_0 zephyr -- -DCONFIG_MDF_DOPPLER_SOURCE_UART=y

# Flash via BOOTSEL mass-storage (RPI-RP2)
west flash --runner uf2
```

## Host Unit Tests

Host tests compile with `-std=c++20 -Wall -Wextra -Werror -Wpedantic -Wconversion -Wshadow` and cover the DSP, filters, lock-free SPSC ring buffer, radar parser, speed tracker, attitude estimator, IMU decimator step/spike tracking, dashboard renderer, telemetry formatter, `FaultSupervisor`, `ControlCoordinator`, and mocked-I2C `Lsm6ds3Imu` / `Ssd1306Display` drivers:

```sh
tools/run_tests.sh            # uses c++ / g++ / clang++
CXX=g++ tools/run_tests.sh
```

## Version

Firmware version `v0.2.1` (Zephyr RTOS C++20 OOP rewrite).
