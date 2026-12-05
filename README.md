# moto-dynamics-fw

Stand-alone motorcycle dynamics display firmware in **Zephyr RTOS C++20** for the **Seeed Studio XIAO RP2350**.

All inputs are onboard sensors — **no GPS, no Bluetooth, no phone**:

- **Speed**: Doppler radar module (analog IF output sampled by the ADC, *or* a digital module reporting speed over UART)
- **Attitude / g-force**: XIAO onboard LSM6DS3TR-C 6-axis IMU
- **Display**: SSD1306 128x64 OLED, dashboard refreshed at **10 Hz**

Built without exceptions, RTTI, or dynamic heap allocation (`new`/`delete`/`malloc`), using pure virtual hardware abstractions (`II2cBus`, `IImuSensor`, `IDopplerSensor`, `IDisplay`, `IWatchdog`, `IStatusLed`) and deterministic static RTOS memory.

## Hardware & Wiring

| XIAO pin | GPIO | Function |
|---|---|---|
| D0 / A0 | 26 | Doppler radar analog IF output (ADC0) |
| D6 | 0 | UART0 TX — to digital radar RX |
| D7 | 1 | UART0 RX — to digital radar TX (115200 8N1) |
| D4 | 6 | I2C1 SDA — OLED (`0x3C`) |
| D5 | 7 | I2C1 SCL — OLED |
| D13 | 17 | I2C0 SCL — onboard LSM6DS3TR-C IMU |
| D14 | 16 | I2C0 SDA — onboard LSM6DS3TR-C IMU |
| Pads | 20/21 | UART1 debug console (`115200 8N1`) |
| — | 25 | User LED (1 Hz heartbeat) |

Mount the board with the USB-C connector pointing forward (`mdf::config::kImuAxisMap` in `config/board_config.hpp` assumes that orientation).

## Architecture (Object-Oriented Zephyr C++20)

Strict acyclic layering (`core` ← `hal` ← `drivers`, `core` ← `app`, `zephyr` → all):

- **`src/core/`**: `types.hpp` (shared value objects & geometry constants), `BiquadLowPass`, `SpscRingBuffer<T, N>` (wait-free ISR-to-thread atomic ring buffer), `FftProcessor<N>`, `DopplerSpectrumEstimator<N>`
- **`src/hal/interfaces.hpp`**: `II2cBus` (including non-retrying `readBurstNoRetry()` for streaming FIFO registers), `IWatchdog`, `IStatusLed`
- **`src/drivers/`**: `IImuSensor`, `IDopplerSensor`, `IDisplay`, `Lsm6ds3Imu` (LSM6DS3TR-C `0x6A` & LSM6DS3 `0x69` register-verified FIFO setup + readback check), `Ssd1306Display` (dirty-span partial I2C flushing), `AnalogDopplerProcessor<N>`
- **`src/app/`**: `ImuDecimator` (non-recursive median-of-3 spike rejection), `DynamicsEstimator`, `RadarFrameParser`, `SpeedTracker`, `FrameBuffer`, `Font5x7`, `DashboardRenderer`, `TelemetryFormatter`, `ControlCoordinator`
- **`zephyr/src/`**: `ZephyrI2cBus`, `ZephyrWatchdog`, `ZephyrGpioLed`, `ZephyrAnalogDopplerSensor` (lock-free triple-buffered 10 kHz ADC capture), `ZephyrUartDopplerSensor` (1024-byte ISR ring buffer + overflow resync), `ZephyrMsgQueue<T, N>`, `FirmwareRunner`, and `main.cpp` composition root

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

Host tests compile with `-std=c++20 -Wall -Wextra -Werror -Wpedantic -Wconversion -Wshadow` and cover the DSP, filters, lock-free SPSC ring buffer, radar parser, speed tracker, attitude estimator, IMU decimator step/spike tracking, dashboard renderer, telemetry formatter, `ControlCoordinator`, and mocked-I2C `Lsm6ds3Imu` / `Ssd1306Display` drivers:

```sh
tools/run_tests.sh            # uses c++ / g++ / clang++
CXX=g++ tools/run_tests.sh
```

## Version

Firmware version `v0.2.1` (Zephyr RTOS C++20 OOP rewrite).
