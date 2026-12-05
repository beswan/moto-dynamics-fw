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

- **`src/hal/interfaces.hpp`**: `II2cBus`, `IWatchdog`, `IStatusLed`
- **`src/core/`**: `BiquadLowPass`, `SpscRingBuffer<T, N>` (wait-free ISR-to-thread atomic ring buffer), `FftProcessor<N>`, `DopplerSpectrumEstimator` (`std::nth_element` median noise floor + parabolic sub-bin interpolation)
- **`src/drivers/`**: `IImuSensor`, `IDopplerSensor`, `IDisplay`, `Lsm6ds3Imu`, `Ssd1306Display` (dirty-span partial I2C flushing), `AnalogDopplerProcessor`, `Font5x7`
- **`src/app/`**: `ImuDecimator`, `DynamicsEstimator`, `RadarFrameParser`, `SpeedTracker`, `FrameBuffer`, `DashboardRenderer`, `TelemetryFormatter`
- **`zephyr/src/`**: `ZephyrI2cBus`, `ZephyrWatchdog`, `ZephyrGpioLed`, `ZephyrAnalogDopplerSensor`, `ZephyrUartDopplerSensor`, `FirmwareRunner` (1 kHz control thread, 10 Hz display thread with dual-liveness watchdog gating), and `main.cpp` composition root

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

Host tests cover the DSP, filters, lock-free SPSC ring buffer, radar parser, speed tracker, attitude estimator, dashboard renderer, telemetry formatter, and mocked-I2C `Lsm6ds3Imu` / `Ssd1306Display` drivers:

```sh
tools/run_tests.sh            # uses c++ / g++ / clang++ (-std=c++20 -Wall -Wextra -Werror)
CXX=g++ tools/run_tests.sh
```

## Version

Firmware version `v0.2.1` (Zephyr RTOS C++20 OOP rewrite).
