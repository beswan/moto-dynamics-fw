/*
 * zephyr_doppler_analog.hpp - analog Doppler IF sensor using Zephyr ADC and dedicated sampler thread.
 */
#pragma once

#include <array>
#include <atomic>
#include <cstdint>

#include <zephyr/device.h>
#include <zephyr/kernel.h>

#include "config/board_config.hpp"
#include "drivers/analog_doppler_proc.hpp"
#include "drivers/sensor_interfaces.hpp"

namespace mdf::zephyr_drivers {

class ZephyrAnalogDopplerSensor final : public drivers::IDopplerSensor {
public:
    static constexpr int kSamplerPriority = 5;

    ZephyrAnalogDopplerSensor(const struct device* adc_dev, uint8_t channel_id,
                              const drivers::AnalogDopplerConfig& cfg) noexcept;

    [[nodiscard]] const char* sourceName() const noexcept override { return "analog"; }
    [[nodiscard]] bool init() noexcept override;
    void pollFast(uint32_t now_ms) noexcept override;
    [[nodiscard]] drivers::DopplerTickSample takeSample(uint32_t now_ms) noexcept override;

    [[nodiscard]] bool isReady() const noexcept override { return initialized_; }
    [[nodiscard]] bool isAlive() const noexcept override { return processor_.isAlive(); }
    [[nodiscard]] uint32_t lateCount() const noexcept override { return n_late_; }

private:
    static void threadEntry(void* p1, void* p2, void* p3) noexcept;
    void samplerLoop() noexcept;
    void startCapture() noexcept;
    [[nodiscard]] bool readOne(uint16_t& sample_out) noexcept;

    const struct device* adc_dev_{nullptr};
    uint8_t channel_id_{0U};
    drivers::AnalogDopplerProcessor processor_;
    std::array<uint16_t, config::kDopplerBlockSamples> sample_buf_{};
    struct k_sem capture_start_{};
    struct k_thread sampler_thread_{};
    std::atomic<bool> block_ready_{false};
    bool initialized_{false};
    bool thread_started_{false};
    uint32_t n_late_{0U};
};

} // namespace mdf::zephyr_drivers
