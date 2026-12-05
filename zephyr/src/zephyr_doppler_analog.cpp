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
    sample_buf_.fill(0U);
    n_late_ = 0U;
    initialized_ = false;
    block_ready_.store(false, std::memory_order_relaxed);

    if (adc_dev_ == nullptr || !device_is_ready(adc_dev_)) {
        return false;
    }

    struct adc_channel_cfg adc_cfg{};
    adc_cfg.gain = ADC_GAIN_1;
    adc_cfg.reference = ADC_REF_INTERNAL;
    adc_cfg.acquisition_time = ADC_ACQ_TIME_DEFAULT;
    adc_cfg.channel_id = channel_id_;

    if (adc_channel_setup(adc_dev_, &adc_cfg) != 0) {
        return false;
    }

    if (!thread_started_) {
        k_sem_init(&capture_start_, 0, 1);
        k_thread_create(&sampler_thread_, g_sampler_stack, K_THREAD_STACK_SIZEOF(g_sampler_stack),
                        &ZephyrAnalogDopplerSensor::threadEntry, this, nullptr, nullptr,
                        kSamplerPriority, 0, K_NO_WAIT);
        k_thread_name_set(&sampler_thread_, "mdf_sampler");
        thread_started_ = true;
    }

    initialized_ = true;
    startCapture();
    return true;
}

void ZephyrAnalogDopplerSensor::startCapture() noexcept
{
    block_ready_.store(false, std::memory_order_release);
    k_sem_give(&capture_start_);
}

bool ZephyrAnalogDopplerSensor::readOne(uint16_t& sample_out) noexcept
{
    int32_t raw = 0;
    struct adc_sequence seq{};
    seq.channels = BIT(channel_id_);
    seq.buffer = &raw;
    seq.buffer_size = sizeof(raw);
    seq.resolution = 12U;
    seq.oversampling = 0U;
    seq.calibrate = false;

    if (adc_read(adc_dev_, &seq) == 0) {
        sample_out = static_cast<uint16_t>(raw);
        return true;
    }
    return false;
}

void ZephyrAnalogDopplerSensor::samplerLoop() noexcept
{
    for (;;) {
        k_sem_take(&capture_start_, K_FOREVER);

        const uint32_t period_cyc = k_us_to_cyc_ceil32(
            static_cast<uint32_t>(1000000.0f / processor_.sampleRateHz() + 0.5f));
        uint32_t next = k_cycle_get_32();

        for (size_t i = 0; i < sample_buf_.size(); ++i) {
            uint16_t sample = 2048U; // mid-rail fallback on failed conversion
            (void)readOne(sample);
            sample_buf_[i] = sample;

            next += period_cyc;
            const int32_t remaining = static_cast<int32_t>(next - k_cycle_get_32());
            if (remaining > 0) {
                k_busy_wait(k_cyc_to_us_ceil32(static_cast<uint32_t>(remaining)));
            }
        }

        block_ready_.store(true, std::memory_order_release);
    }
}

void ZephyrAnalogDopplerSensor::threadEntry(void* p1, void* p2, void* p3) noexcept
{
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    auto* self = static_cast<ZephyrAnalogDopplerSensor*>(p1);
    self->samplerLoop();
}

void ZephyrAnalogDopplerSensor::pollFast(uint32_t /*now_ms*/) noexcept {}

drivers::DopplerTickSample ZephyrAnalogDopplerSensor::takeSample(uint32_t now_ms) noexcept
{
    drivers::DopplerTickSample out{};
    if (!initialized_) {
        return out;
    }
    if (!block_ready_.load(std::memory_order_acquire)) {
        ++n_late_;
        return out;
    }

    out.has_sample = true;
    out.measurement = processor_.processBlock(sample_buf_, now_ms);
    startCapture();
    return out;
}

} // namespace mdf::zephyr_drivers
