#include "zephyr_doppler_analog.hpp"

#include <zephyr/drivers/adc.h>

namespace mdf::zephyr_drivers {

namespace {

K_THREAD_STACK_DEFINE(g_sampler_stack, 1536);

} // namespace

ZephyrAnalogDopplerSensor::ZephyrAnalogDopplerSensor(const struct device* adc_dev,
                                                     uint8_t channel_id,
                                                     const drivers::AnalogDopplerConfig& cfg) noexcept
    : adc_dev_(adc_dev), channel_id_(channel_id), processor_(cfg)
{
}

bool ZephyrAnalogDopplerSensor::init() noexcept
{
    n_late_ = 0U;
    block_stale_ = false;
    has_block_.store(false, std::memory_order_release);

    if (!processor_.isConfigured()) {
        initialized_.store(false, std::memory_order_release);
        return false;
    }

    if (adc_dev_ == nullptr || !device_is_ready(adc_dev_)) {
        initialized_.store(false, std::memory_order_release);
        return false;
    }

    struct adc_channel_cfg adc_cfg{};
    adc_cfg.gain = ADC_GAIN_1;
    adc_cfg.reference = ADC_REF_INTERNAL;
    adc_cfg.acquisition_time = ADC_ACQ_TIME_DEFAULT;
    adc_cfg.channel_id = channel_id_;

    if (adc_channel_setup(adc_dev_, &adc_cfg) != 0) {
        initialized_.store(false, std::memory_order_release);
        return false;
    }

    if (!thread_started_) {
        for (auto& buf : buffers_) {
            buf.fill(0U);
        }
        producer_idx_ = 0U;
        consumer_idx_ = 1U;
        shared_slot_.store(2U, std::memory_order_release);
        initialized_.store(true, std::memory_order_release);

        k_thread_create(&sampler_thread_, g_sampler_stack, K_THREAD_STACK_SIZEOF(g_sampler_stack),
                        &ZephyrAnalogDopplerSensor::threadEntry, this, nullptr, nullptr,
                        kSamplerPriority, 0, K_NO_WAIT);
        k_thread_name_set(&sampler_thread_, "mdf_sampler");
        thread_started_ = true;
    } else {
        initialized_.store(true, std::memory_order_release);
    }

    return true;
}

bool ZephyrAnalogDopplerSensor::readOne(uint16_t& sample_out) noexcept
{
    uint16_t raw = 0U;
    struct adc_sequence seq{};
    seq.channels = BIT(channel_id_);
    seq.buffer = &raw;
    seq.buffer_size = sizeof(raw);
    seq.resolution = 12U;
    seq.oversampling = 0U;
    seq.calibrate = false;

    if (adc_read(adc_dev_, &seq) == 0) {
        sample_out = raw;
        return true;
    }
    return false;
}

void ZephyrAnalogDopplerSensor::samplerLoop() noexcept
{
    const uint32_t period_cyc = k_us_to_cyc_ceil32(
        static_cast<uint32_t>(1000000.0f / processor_.sampleRateHz() + 0.5f));

    for (;;) {
        if (!initialized_.load(std::memory_order_acquire)) {
            k_sleep(K_MSEC(50));
            continue;
        }

        auto& dst = buffers_[producer_idx_];
        auto& meta = meta_[producer_idx_];
        uint32_t adc_errors = 0U;
        uint32_t max_gap_us = 0U;

        const uint32_t t_start = k_cycle_get_32();
        uint32_t prev_cyc = t_start;
        uint32_t next = t_start;

        for (size_t i = 0; i < dst.size(); ++i) {
            const uint32_t now_cyc = k_cycle_get_32();
            const uint32_t gap_us = k_cyc_to_us_floor32(now_cyc - prev_cyc);
            if (gap_us > max_gap_us) {
                max_gap_us = gap_us;
            }
            prev_cyc = now_cyc;

            uint16_t sample = 2048U;
            if (!readOne(sample)) {
                ++adc_errors;
            }
            dst[i] = sample;

            next += period_cyc;
            const int32_t remaining = static_cast<int32_t>(next - k_cycle_get_32());
            if (remaining > 0) {
                k_busy_wait(k_cyc_to_us_ceil32(static_cast<uint32_t>(remaining)));
            }
        }

        const uint32_t elapsed_us = k_cyc_to_us_floor32(k_cycle_get_32() - t_start);
        meta.measured_fs_hz = (elapsed_us > 0U)
                                  ? (static_cast<float>(dst.size()) * 1e6f /
                                     static_cast<float>(elapsed_us))
                                  : 0.0f;
        meta.max_gap_us = max_gap_us;
        meta.adc_errors = adc_errors;

        last_block_ms_.store(k_uptime_get_32(), std::memory_order_release);
        has_block_.store(true, std::memory_order_release);

        // Publish finished buffer via lock-free triple-buffer slot exchange.
        const uint8_t prev = shared_slot_.exchange(
            static_cast<uint8_t>(producer_idx_ | kReadyBit), std::memory_order_acq_rel);
        producer_idx_ = prev & kSlotMask;
    }
}

void ZephyrAnalogDopplerSensor::threadEntry(void* p1, void* p2, void* p3) noexcept
{
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<ZephyrAnalogDopplerSensor*>(p1)->samplerLoop();
}

void ZephyrAnalogDopplerSensor::pollFast(uint32_t /*now_ms*/) noexcept {}

core::DopplerTickSample ZephyrAnalogDopplerSensor::takeSample(uint32_t now_ms) noexcept
{
    core::DopplerTickSample out{};
    if (!initialized_.load(std::memory_order_acquire)) {
        return out;
    }

    if (has_block_.load(std::memory_order_acquire)) {
        const uint32_t last_ms = last_block_ms_.load(std::memory_order_acquire);
        block_stale_ =
            static_cast<int32_t>(now_ms - last_ms) >= static_cast<int32_t>(config::kRadarFaultMs);
    }

    if ((shared_slot_.load(std::memory_order_acquire) & kReadyBit) == 0U) {
        ++n_late_;
        return out;
    }

    const uint8_t prev = shared_slot_.exchange(consumer_idx_, std::memory_order_acq_rel);
    consumer_idx_ = prev & kSlotMask;
    block_stale_ = false;

    out.has_sample = true;
    out.measurement = processor_.processBlock(
        buffers_[consumer_idx_],
        meta_[consumer_idx_].measured_fs_hz,
        meta_[consumer_idx_].max_gap_us,
        meta_[consumer_idx_].adc_errors,
        now_ms);
    return out;
}

} // namespace mdf::zephyr_drivers
