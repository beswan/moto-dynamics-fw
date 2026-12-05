#include "zephyr_doppler_analog.hpp"

#include <cerrno>

namespace mdf::zephyr_drivers {

namespace {

static_assert(config::kDopplerBlockSamples >= 2U && config::kDopplerBlockSamples <= 65535U,
              "Analog Doppler block size must fit Zephyr adc_sequence_options::extra_samplings");

constexpr uint32_t kMaxConsecutiveAdcFailures = 3U;
constexpr int32_t kAdcBlockTimeoutMs = 250;
constexpr int kMaxWedgedWaitRetries = 2;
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
    block_stale_.store(false, std::memory_order_release);
    init_ms_.store(k_uptime_get_32(), std::memory_order_release);

    if (hw_wedged_.load(std::memory_order_acquire)) {
        healthy_.store(false, std::memory_order_release);
        return false;
    }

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

    if (!thread_started_) {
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

        has_block_.store(false, std::memory_order_release);
        latest_alive_.store(false, std::memory_order_release);
        last_block_ms_.store(0U, std::memory_order_release);
        healthy_.store(true, std::memory_order_release);
        raw_buf_.fill(2048U);
        slots_.reset();
        k_poll_signal_init(&adc_sig_);
        initialized_.store(true, std::memory_order_release);

        k_thread_create(&sampler_thread_, g_sampler_stack, K_THREAD_STACK_SIZEOF(g_sampler_stack),
                        &ZephyrAnalogDopplerSensor::threadEntry, this, nullptr, nullptr,
                        kSamplerPriority, 0, K_NO_WAIT);
        k_thread_name_set(&sampler_thread_, "mdf_sampler");
        thread_started_ = true;
        return true;
    }

    // Sampler thread owns healthy_ updates once started; do not claim recovery optimistically
    // unless a real ADC block has actually completed cleanly.
    initialized_.store(true, std::memory_order_release);
    return healthy_.load(std::memory_order_acquire);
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
        isr_start_cyc_.store(now_cyc, std::memory_order_relaxed);
        isr_prev_cyc_.store(now_cyc, std::memory_order_relaxed);
        isr_max_gap_us_.store(0U, std::memory_order_relaxed);
        isr_callbacks_.store(1U, std::memory_order_relaxed);
        return;
    }

    const uint32_t prev_cyc = isr_prev_cyc_.load(std::memory_order_relaxed);
    const uint32_t gap_us = k_cyc_to_us_floor32(now_cyc - prev_cyc);
    if (gap_us > isr_max_gap_us_.load(std::memory_order_relaxed)) {
        isr_max_gap_us_.store(gap_us, std::memory_order_relaxed);
    }
    isr_prev_cyc_.store(now_cyc, std::memory_order_relaxed);
    isr_callbacks_.fetch_add(1U, std::memory_order_relaxed);
    if (sampling_index == static_cast<uint16_t>(config::kDopplerBlockSamples - 1U)) {
        isr_end_cyc_.store(now_cyc, std::memory_order_relaxed);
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

        isr_callbacks_.store(0U, std::memory_order_relaxed);
        k_poll_signal_reset(&adc_sig_);
        struct k_poll_event evt{};
        k_poll_event_init(&evt, K_POLL_TYPE_SIGNAL, K_POLL_MODE_NOTIFY_ONLY, &adc_sig_);

        const int start_rc = adc_read_async(adc_dev_, &seq, &adc_sig_);
        if (start_rc != 0) {
            adc_err_faults_.fetch_add(1U, std::memory_order_relaxed);
            if (++consecutive_fail >= kMaxConsecutiveAdcFailures) {
                healthy_.store(false, std::memory_order_release);
                latest_alive_.store(false, std::memory_order_release);
            }
            k_sleep(K_MSEC(20));
            continue;
        }

        const int poll_rc = k_poll(&evt, 1, K_MSEC(kAdcBlockTimeoutMs));
        if (poll_rc != 0) {
            hw_wedged_.store(true, std::memory_order_release);
            healthy_.store(false, std::memory_order_release);
            latest_alive_.store(false, std::memory_order_release);
            adc_err_faults_.fetch_add(1U, std::memory_order_relaxed);
            bool late_completed = false;
            for (int retry = 0; retry < kMaxWedgedWaitRetries; ++retry) {
                if (k_poll(&evt, 1, K_MSEC(200)) == 0) {
                    late_completed = true;
                    break;
                }
            }
            if (!late_completed) {
                // ADC interrupt never fired; exit sampler cleanly so FaultSupervisor latches
                // permanent terminal failure instead of spinning in an unbounded wait loop.
                initialized_.store(false, std::memory_order_release);
                return;
            }
            hw_wedged_.store(false, std::memory_order_release);
            continue;
        }

        unsigned int signaled = 0U;
        int sig_status = 0;
        k_poll_signal_check(&adc_sig_, &signaled, &sig_status);
        if (signaled == 0U || sig_status != 0) {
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

        const uint32_t cb_count = isr_callbacks_.load(std::memory_order_acquire);
        const uint32_t start_cyc = isr_start_cyc_.load(std::memory_order_acquire);
        const uint32_t end_cyc = isr_end_cyc_.load(std::memory_order_acquire);
        const uint32_t max_gap = isr_max_gap_us_.load(std::memory_order_acquire);

        const uint32_t elapsed_us = (cb_count >= 2U) ? k_cyc_to_us_floor32(end_cyc - start_cyc) : 0U;
        const float measured_fs_hz =
            (cb_count >= 2U && elapsed_us > 0U)
                ? (static_cast<float>(cb_count - 1U) * 1e6f / static_cast<float>(elapsed_us))
                : 0.0f;
        const uint32_t missing_samples =
            (cb_count < config::kDopplerBlockSamples)
                ? (static_cast<uint32_t>(config::kDopplerBlockSamples) - cb_count)
                : 0U;

        const uint32_t now_ms = k_uptime_get_32();
        const core::RadarMeasurement meas = processor_.processBlock(
            raw_buf_, measured_fs_hz, max_gap, missing_samples, now_ms);

        last_block_ms_.store(now_ms, std::memory_order_release);
        has_block_.store(true, std::memory_order_release);
        latest_alive_.store(processor_.isAlive(), std::memory_order_release);
        proc_faults_.store(processor_.saturatedCount() + processor_.timingInvalidCount(),
                           std::memory_order_relaxed);

        slots_.producerSlot().meas = meas;
        slots_.publish();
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
        !healthy_.load(std::memory_order_acquire) ||
        hw_wedged_.load(std::memory_order_acquire)) {
        return out;
    }

    ProcessedSlot slot{};
    if (!slots_.consume(slot)) {
        return out;
    }

    out.has_sample = true;
    out.measurement = slot.meas;
    return out;
}

} // namespace mdf::zephyr_drivers
