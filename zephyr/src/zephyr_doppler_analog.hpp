/*
 * zephyr_doppler_analog.hpp - ISR-timer-paced 10 kHz analog Doppler IF sensor
 * using Zephyr ADC sequence callbacks and lock-free triple-buffered processed slots.
 */
#pragma once

#include <array>
#include <atomic>
#include <cstdint>

#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/kernel.h>

#include "config/app_config.hpp"
#include "config/board_config.hpp"
#include "core/triple_buffer.hpp"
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
    [[nodiscard]] core::DopplerTickSample takeSample(uint32_t now_ms) noexcept override;

    [[nodiscard]] bool isReady() const noexcept override
    {
        return initialized_.load(std::memory_order_acquire);
    }
    [[nodiscard]] bool isHealthy() const noexcept override
    {
        return initialized_.load(std::memory_order_acquire) &&
               healthy_.load(std::memory_order_acquire) &&
               !hw_wedged_.load(std::memory_order_acquire) &&
               !block_stale_.load(std::memory_order_acquire);
    }
    [[nodiscard]] bool isAlive() const noexcept override
    {
        return isHealthy() && has_block_.load(std::memory_order_acquire) &&
               latest_alive_.load(std::memory_order_acquire);
    }
    [[nodiscard]] uint32_t faultCount() const noexcept override
    {
        return n_stale_faults_ + proc_faults_.load(std::memory_order_relaxed) +
               adc_err_faults_.load(std::memory_order_relaxed);
    }

private:
    struct ProcessedSlot {
        core::RadarMeasurement meas{};
    };

    static void threadEntry(void* p1, void* p2, void* p3) noexcept;
    static enum adc_action adcSequenceCallback(const struct device* dev,
                                               const struct adc_sequence* sequence,
                                               uint16_t sampling_index) noexcept;
    void handleSampleIsr(uint16_t sampling_index) noexcept;
    void samplerLoop() noexcept;

    const struct device* adc_dev_{nullptr};
    uint8_t channel_id_{0U};
    drivers::AnalogDopplerProcessor<config::kDopplerFftSize> processor_;

    std::array<uint16_t, config::kDopplerBlockSamples> raw_buf_{};
    std::atomic<uint32_t> isr_start_cyc_{0U};
    std::atomic<uint32_t> isr_prev_cyc_{0U};
    std::atomic<uint32_t> isr_end_cyc_{0U};
    std::atomic<uint32_t> isr_max_gap_us_{0U};
    std::atomic<uint32_t> isr_callbacks_{0U};

    core::TripleBuffer<ProcessedSlot> slots_{};

    struct k_thread sampler_thread_{};
    struct k_poll_signal adc_sig_{};
    std::atomic<bool> initialized_{false};
    std::atomic<bool> healthy_{false};
    std::atomic<bool> hw_wedged_{false};
    std::atomic<bool> has_block_{false};
    std::atomic<bool> latest_alive_{false};
    std::atomic<bool> block_stale_{false};
    std::atomic<uint32_t> init_ms_{0U};
    std::atomic<uint32_t> last_block_ms_{0U};
    std::atomic<uint32_t> proc_faults_{0U};
    std::atomic<uint32_t> adc_err_faults_{0U};
    bool thread_started_{false};
    uint32_t n_stale_faults_{0U};
};

} // namespace mdf::zephyr_drivers
