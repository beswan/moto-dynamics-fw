/*
 * zephyr_doppler_analog.hpp - lock-free triple-buffered analog Doppler IF sensor
 * using Zephyr ADC and continuous background sampling thread.
 *
 * Design note: Zephyr's RP2350 ADC driver currently exposes no hardware DMA/timer-paced
 * continuous scan API, so sampling runs in a dedicated priority-5 thread paced by
 * k_cycle_get_32() while control (prio 3) and display (prio 4) remain preemptible.
 * Triple-buffering eliminates inter-block stalls so FFT processing never halves the 10 Hz
 * cadence, and per-block measured sample rate + ADC error counts reject jittered blocks.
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
    [[nodiscard]] core::DopplerTickSample takeSample(uint32_t now_ms) noexcept override;

    [[nodiscard]] bool isReady() const noexcept override { return initialized_; }
    [[nodiscard]] bool isAlive() const noexcept override { return processor_.isAlive(); }

    [[nodiscard]] uint32_t lateCount() const noexcept { return n_late_; }

private:
    struct BlockMeta {
        float measured_fs_hz{0.0f};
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
    bool thread_started_{false};
    uint32_t n_late_{0U};
};

} // namespace mdf::zephyr_drivers
