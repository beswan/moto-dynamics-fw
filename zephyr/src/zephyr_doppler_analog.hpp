/*
 * zephyr_doppler_analog.hpp - lock-free triple-buffered analog Doppler IF sensor
 * using Zephyr ADC and continuous background sampling thread.
 *
 * Priority design note: because Zephyr's RP2350 ADC driver exposes no hardware DMA/timer
 * continuous scan trigger and sampling runs in a busy-wait-paced loop, kSamplerPriority
 * must remain lower (higher numeric value) than control (3) and display (4) so display
 * refreshes cannot starve. Each captured block records measured sample rate and worst-case
 * inter-sample preemption gap so jittered blocks are rejected deterministically.
 */
#pragma once

#include <array>
#include <atomic>
#include <cstdint>

#include <zephyr/device.h>
#include <zephyr/kernel.h>

#include "config/app_config.hpp"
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
    [[nodiscard]] core::DopplerTickSample takeSample(uint32_t now_ms) noexcept override;

    [[nodiscard]] bool isReady() const noexcept override { return initialized_; }
    [[nodiscard]] bool isAlive() const noexcept override
    {
        return has_block_.load(std::memory_order_acquire) && !block_stale_ &&
               processor_.isAlive();
    }
    [[nodiscard]] uint32_t faultCount() const noexcept override
    {
        return n_late_ + processor_.saturatedCount() + processor_.timingInvalidCount();
    }

    [[nodiscard]] uint32_t lateCount() const noexcept { return n_late_; }

private:
    struct BlockMeta {
        float measured_fs_hz{0.0f};
        uint32_t max_gap_us{0U};
        uint32_t adc_errors{0U};
    };

    static constexpr uint8_t kReadyBit = 0x80U;
    static constexpr uint8_t kSlotMask = 0x03U;

    static void threadEntry(void* p1, void* p2, void* p3) noexcept;
    void samplerLoop() noexcept;
    [[nodiscard]] bool readOne(uint16_t& sample_out) noexcept;

    const struct device* adc_dev_{nullptr};
    uint8_t channel_id_{0U};
    drivers::AnalogDopplerProcessor<config::kDopplerFftSize> processor_;

    std::array<std::array<uint16_t, config::kDopplerBlockSamples>, 3> buffers_{};
    std::array<BlockMeta, 3> meta_{};
    uint8_t producer_idx_{0U};
    uint8_t consumer_idx_{1U};
    std::atomic<uint8_t> shared_slot_{2U};

    struct k_thread sampler_thread_{};
    std::atomic<bool> initialized_{false};
    std::atomic<bool> has_block_{false};
    std::atomic<uint32_t> last_block_ms_{0U};
    bool block_stale_{false};
    bool thread_started_{false};
    uint32_t n_late_{0U};
};

} // namespace mdf::zephyr_drivers
