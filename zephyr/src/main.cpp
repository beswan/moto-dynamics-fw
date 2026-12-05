/*
 * main.cpp - Zephyr RTOS composition root for moto-dynamics-fw (Seeed XIAO RP2350).
 */
#include <cstdio>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pinctrl.h>

#include "config/app_config.hpp"
#include "config/board_config.hpp"
#include "drivers/lsm6ds3.hpp"
#include "drivers/ssd1306.hpp"
#include "firmware_runner.hpp"
#include "zephyr_housekeeping.hpp"
#include "zephyr_i2c_bus.hpp"

#if defined(MDF_DOPPLER_SOURCE_UART)
#include "zephyr_doppler_uart.hpp"
#else
#include "zephyr_doppler_analog.hpp"
#endif

static_assert(mdf::config::kImuOdrHz == mdf::drivers::Lsm6ds3Imu::kOdrHz,
              "Board IMU ODR constant must match driver configuration");
static_assert(mdf::config::kImuCandidateAddrs == mdf::drivers::Lsm6ds3Imu::kDefaultCandidateAddrs,
              "IMU candidate addresses must stay in sync with driver defaults");
static_assert(mdf::config::kImuBatchSize <= mdf::app::ControlCoordinator::kMaxImuBatchCapacity,
              "kImuBatchSize exceeds ControlCoordinator batch buffer");

namespace {

void printBootBanner(const mdf::drivers::IImuSensor& imu,
                     const mdf::drivers::IDopplerSensor& doppler,
                     const mdf::hal::IWatchdog& watchdog,
                     bool imu_ok, bool oled_ok) noexcept
{
    std::printf("\n# %s %s (zephyr c++20)\n", mdf::config::kFirmwareName,
                mdf::config::kFirmwareVersion);
    std::printf("# board: %s, watchdog: %s (%lu ms)\n", CONFIG_BOARD,
                watchdog.isActive() ? "active" : "disabled",
                static_cast<unsigned long>(watchdog.effectiveTimeoutMs()));
#if defined(MDF_DOPPLER_SOURCE_UART)
    std::printf("# doppler: %s, baud=%lu, timeout=%lu ms\n", doppler.sourceName(),
                static_cast<unsigned long>(mdf::config::kDopplerUartBaud),
                static_cast<unsigned long>(mdf::config::kDopplerUartTimeoutMs));
#else
    std::printf("# doppler: %s, fs=%.0f Hz, hz_per_kmh=%.2f, mount=%.0f deg\n",
                doppler.sourceName(),
                static_cast<double>(mdf::config::kDopplerSampleHz),
                static_cast<double>(mdf::config::kDopplerHzPerKmh),
                static_cast<double>(mdf::config::kDopplerMountAngleDeg));
#endif
    std::printf("# imu: %s (addr 0x%02X, who 0x%02X), oled: %s\n",
                imu_ok ? "ok" : "NOT FOUND", imu.address(), imu.whoAmI(),
                oled_ok ? "ok" : "NOT FOUND");
    std::printf("# telemetry: t_ms,speed_kmh,speed_valid,roll_deg,pitch_deg,yaw_dps,g_long,g_lat,snr_db\n");
}

PINCTRL_DT_DEFINE(DT_NODELABEL(i2c0));
PINCTRL_DT_DEFINE(DT_NODELABEL(i2c1));

mdf::zephyr_hal::ZephyrI2cBus g_imu_bus{
    DEVICE_DT_GET(DT_NODELABEL(i2c0)),
    mdf::config::kImuI2cBaud,
    mdf::zephyr_hal::I2cRecoveryPins{
        .sda = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), imu_sda_gpios),
        .scl = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), imu_scl_gpios),
        .pcfg = PINCTRL_DT_DEV_CONFIG_GET(DT_NODELABEL(i2c0)),
    },
};
mdf::zephyr_hal::ZephyrI2cBus g_oled_bus{
    DEVICE_DT_GET(DT_NODELABEL(i2c1)),
    mdf::config::kOledI2cBaud,
    mdf::zephyr_hal::I2cRecoveryPins{
        .sda = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), oled_sda_gpios),
        .scl = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), oled_scl_gpios),
        .pcfg = PINCTRL_DT_DEV_CONFIG_GET(DT_NODELABEL(i2c1)),
    },
};
mdf::zephyr_hal::ZephyrWatchdog g_watchdog{DEVICE_DT_GET(DT_ALIAS(watchdog0))};
mdf::zephyr_hal::ZephyrGpioLed g_led{GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios)};

mdf::drivers::Lsm6ds3Imu g_imu{g_imu_bus, mdf::config::kImuCandidateAddrs};
mdf::drivers::Ssd1306Display g_oled{g_oled_bus, mdf::config::kOledI2cAddr};

#if defined(MDF_DOPPLER_SOURCE_UART)
mdf::zephyr_drivers::ZephyrUartDopplerSensor g_doppler{
    DEVICE_DT_GET(DT_NODELABEL(uart0)),
    mdf::config::kDopplerUartUnitToKmh,
    mdf::config::kDopplerUartTimeoutMs,
};
#else
mdf::zephyr_drivers::ZephyrAnalogDopplerSensor g_doppler{
    DEVICE_DT_GET(DT_NODELABEL(adc)),
    mdf::config::kDopplerAdcChannelId,
    mdf::drivers::AnalogDopplerConfig{
        .fs_hz = mdf::config::kDopplerSampleHz,
        .full_scale_v = mdf::config::kDopplerAdcFullScaleV,
        .hz_per_kmh = mdf::config::kDopplerHzPerKmh,
        .mount_angle_deg = mdf::config::kDopplerMountAngleDeg,
        .band =
            mdf::core::DopplerBand{
                .f_min_hz = mdf::config::kDopplerBandFminHz,
                .f_max_hz = mdf::config::kDopplerBandFmaxHz,
                .min_snr_db = mdf::config::kDopplerMinSnrDb,
                .min_amp_v = mdf::config::kDopplerMinAmpV,
            },
    },
};
#endif

mdf::app::ControlConfig makeControlConfig() noexcept
{
    mdf::app::ControlConfig cfg{};
    cfg.control_div = mdf::config::kControlDiv;
    cfg.update_period_ms = mdf::config::kUpdatePeriodMs;
    cfg.display_alive_timeout_ms = mdf::config::kDisplayAliveTimeoutMs;
    cfg.imu_batch_size = mdf::config::kImuBatchSize;
    cfg.imu_axis_map = mdf::config::kImuAxisMap;
    cfg.dynamics_cfg.control_hz = static_cast<float>(mdf::config::kControlHz);
    cfg.supervision_cfg.health_period_ms = mdf::config::kHealthPeriodMs;
    cfg.supervision_cfg.imu_max_errors_per_period = mdf::config::kImuMaxErrorsBeforeReinit;
    cfg.supervision_cfg.radar_fault_ms = mdf::config::kRadarFaultMs;
    return cfg;
}

mdf::zephyr_app::FirmwareRunner g_runner{
    g_imu, g_doppler, g_oled, g_watchdog, g_led, makeControlConfig()};

} // namespace

int main(void)
{
    // Arm hardware watchdog early so a wedged I2C/sensor bus during boot recovers cleanly.
    (void)g_watchdog.start();
    (void)g_led.init();
    g_watchdog.feed();

    const bool imu_ok = g_imu.init();
    g_watchdog.feed();

    const bool oled_ok = g_oled.init();
    g_watchdog.feed();

    (void)g_doppler.init();
    g_watchdog.feed();

    printBootBanner(g_imu, g_doppler, g_watchdog, imu_ok, oled_ok);
    g_runner.start();
    return 0;
}
