#include "zephyr_doppler_analog.hpp"

namespace mdf::zephyr_drivers {

namespace {

static_assert(config::kDopplerBlockSamples >= 2U && config::kDopplerBlockSamples <= 65535U,
              "Analog Doppler block size must fit Zephyr adc_sequence_options::extra_samplings");

constexpr uint32_t kMaxConsecutiveAdcFailures = 3U;
K_THREAD_STACK_DEFINE(g_sampler_stack, 2560);

} // namespace

ZephyrAnalogDopplerSensor::ZephyrAnalogDopplerSensor(const struct device* adc_dev,
                                                     uint8_t channel_id,
                                                     const drivers::AnalogDopplerConfig& cfg) noexcept
    : adc_dev_(adc_dev), channel_id_(channel_id), processor_(cfg)
{
}

bool ZephyrAnalogDopplerSensor::init() noexcept
{
    n_stale_faults_ = 0U;
    block_stale_.store(false, std::memory_order_release);
    has_block_.store(false, std::memory_order_release);
    latest_alive_.store(false, std::memory_order_release);
    last_block_ms_.store(0U, std::memory_order_release);
    init_ms_.store(k_uptime_get_32(), std::memory_order_release);

    if (!processor_.isConfigured()) {
        healthy_.store(false, std::memory_order_release);
        initialized_.store(false, std::memory_order_release);
        return false;
    }

    if (adc_dev_ == nullptr || !device_is_ready(adc_dev_)) {
        healthy_.store(false, std::memory_order_release);
        initialized_.store(false, std::memory_order_release);
        return false;
    }

    struct adc_channel_cfg adc_cfg{};
    adc_cfg.gain = ADC_GAIN_1;
    adc_cfg.reference = ADC_REF_INTERNAL;
    adc_cfg.acquisition_time = ADC_ACQ_TIME_DEFAULT;
    adc_cfg.channel_id = channel_id_;

    if (adc_channel_setup(adc_dev_, &adc_cfg) != 0) {
        healthy_.store(false, std::memory_order_release);
        initialized_.store(false, std::memory_order_release);
        return false;
    }

    healthy_.store(true, std::memory_order_release);

    if (!thread_started_) {
        raw_buf_.fill(2048U);
        slots_.fill(ProcessedSlot{});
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

enum adc_action ZephyrAnalogDopplerSensor::adcSequenceCallback(
    const struct device* dev, const struct adc_sequence* sequence, uint16_t sampling_index) noexcept
{
    ARG_UNUSED(dev);
    if (sequence != nullptr && sequence->options != nullptr &&
        sequence->options->user_data != nullptr) {
        static_cast<ZephyrAnalogDopplerSensor*>(sequence->options->user_data)
            ->handleSampleIsr(sampling_index);
    }
    return ADC_ACTION_CONTINUE;
}

void ZephyrAnalogDopplerSensor::handleSampleIsr(uint16_t sampling_index) noexcept
{
    const uint32_t now_cyc = k_cycle_get_32();
    if (sampling_index == 0U) {
        isr_start_cyc_ = now_cyc;
        isr_prev_cyc_ = now_cyc;
        isr_max_gap_us_ = 0U;
        return;
    }

    const uint32_t gap_us = k_cyc_to_us_floor32(now_cyc - isr_prev_cyc_);
    if (gap_us > isr_max_gap_us_) {
        isr_max_gap_us_ = gap_us;
    }
    isr_prev_cyc_ = now_cyc;
    if (sampling_index == static_cast<uint16_t>(config::kDopplerBlockSamples - 1U)) {
        isr_end_cyc_ = now_cyc;
    }
}

void ZephyrAnalogDopplerSensor::samplerLoop() noexcept
{
    const uint32_t sample_interval_us =
        static_cast<uint32_t>(1000000.0f / processor_.sampleRateHz() + 0.5f);

    struct adc_sequence_options opts{};
    opts.interval_us = sample_interval_us;
    opts.callback = &ZephyrAnalogDopplerSensor::adcSequenceCallback;
    opts.user_data = this;
    opts.extra_samplings = static_cast<uint16_t>(config::kDopplerBlockSamples - 1U);

    struct adc_sequence seq{};
    seq.options = &opts;
    seq.channels = BIT(channel_id_);
    seq.buffer = raw_buf_.data();
    seq.buffer_size = sizeof(raw_buf_);
    seq.resolution = 12U;
    seq.oversampling = 0U;
    seq.calibrate = false;

    uint32_t consecutive_fail = 0U;

    for (;;) {
        if (!initialized_.load(std::memory_order_acquire)) {
            k_sleep(K_MSEC(50));
            continue;
        }

        const int rc = adc_read(adc_dev_, &seq);
        if (rc != 0) {
            adc_err_faults_.fetch_add(1U, std::memory_order_relaxed);
            if (++consecutive_fail >= kMaxConsecutiveAdcFailures) {
                healthy_.store(false, std::memory_order_release);
                latest_alive_.store(false, std::memory_order_release);
            }
            k_sleep(K_MSEC(20));
            continue;
        }

        consecutive_fail = 0U;
        healthy_.store(true, std::memory_order_release);

        const uint32_t elapsed_us = k_cyc_to_us_floor32(isr_end_cyc_ - isr_start_cyc_);
        const float measured_fs_hz =
            (elapsed_us > 0U)
                ? (static_cast<float>(config::kDopplerBlockSamples - 1U) * 1e6f /
                   static_cast<float>(elapsed_us))
                : 0.0f;

        const uint32_t now_ms = k_uptime_get_32();
        const core::RadarMeasurement meas = processor_.processBlock(
            raw_buf_, measured_fs_hz, isr_max_gap_us_, 0U, now_ms);

        last_block_ms_.store(now_ms, std::memory_order_release);
        has_block_.store(true, std::memory_order_release);
        latest_alive_.store(processor_.isAlive(), std::memory_order_release);
        proc_faults_.store(processor_.saturatedCount() + processor_.timingInvalidCount(),
                           std::memory_order_relaxed);

        slots_[producer_idx_].meas = meas;

        // Publish processed result via lock-free triple-buffer slot exchange.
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

void ZephyrAnalogDopplerSensor::pollFast(uint32_t now_ms) noexcept
{
    if (!initialized_.load(std::memory_order_acquire)) {
        return;
    }
    const uint32_t ref_ms = has_block_.load(std::memory_order_acquire)
                                ? last_block_ms_.load(std::memory_order_acquire)
                                : init_ms_.load(std::memory_order_acquire);
    const bool stale =
        static_cast<int32_t>(now_ms - ref_ms) >= static_cast<int32_t>(config::kRadarFaultMs);
    const bool was_stale = block_stale_.exchange(stale, std::memory_order_acq_rel);
    if (stale && !was_stale) {
        ++n_stale_faults_;
    }
}

core::DopplerTickSample ZephyrAnalogDopplerSensor::takeSample(uint32_t /*now_ms*/) noexcept
{
    core::DopplerTickSample out{};
    if (!initialized_.load(std::memory_order_acquire) ||
        !healthy_.load(std::memory_order_acquire)) {
        return out;
    }

    if ((shared_slot_.load(std::memory_order_acquire) & kReadyBit) == 0U) {
        return out;
    }

    const uint8_t prev = shared_slot_.exchange(consumer_idx_, std::memory_order_acq_rel);
    consumer_idx_ = prev & kSlotMask;

    out.has_sample = true;
    out.measurement = slots_[consumer_idx_].meas;
    return out;
}

} // namespace mdf::zephyr_drivers
