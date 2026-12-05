#include "drivers/analog_doppler_proc.hpp"

#include <cmath>

#include "core/filter.hpp"

namespace mdf::drivers {

AnalogDopplerProcessor::AnalogDopplerProcessor(const AnalogDopplerConfig& cfg) noexcept
{
    configure(cfg);
}

void AnalogDopplerProcessor::configure(const AnalogDopplerConfig& cfg) noexcept
{
    cfg_ = cfg;
    cos_mount_ = std::cos(cfg.mount_angle_deg * core::kDegToRad);
    last_ = core::DopplerResult{};
    rms_v_ = 0.0f;
    alive_ = false;
    n_blocks_ = 0U;
    n_valid_ = 0U;
    n_saturated_ = 0U;
    n_dead_ = 0U;
}

RadarMeasurement AnalogDopplerProcessor::processBlock(std::span<const uint16_t> samples,
                                                      uint32_t now_ms) noexcept
{
    RadarMeasurement meas{};
    meas.t_ms = now_ms;
    ++n_blocks_;

    if (samples.empty()) {
        rms_v_ = 0.0f;
        alive_ = false;
        ++n_dead_;
        return meas;
    }

    // Connected front-end delivers noise/signal; disconnected input sits flat.
    const float lsb_v = cfg_.full_scale_v / 4095.0f;
    float acc = 0.0f;
    for (const uint16_t s : samples) {
        const float x = (static_cast<float>(s) - 2048.0f) * lsb_v;
        acc += x * x;
    }
    rms_v_ = std::sqrt(acc / static_cast<float>(samples.size()));
    alive_ = rms_v_ > 0.003f;
    if (!alive_) {
        ++n_dead_;
    }
    if (core::isAdcSaturated(samples)) {
        ++n_saturated_;
    }

    last_ = core::DopplerResult{};
    if (estimator_.estimate(samples, cfg_.fs_hz, cfg_.full_scale_v, cfg_.band, last_)) {
        meas.valid = true;
        meas.speed_kmh = core::dopplerHzToKmh(last_.freq_hz, cfg_.hz_per_kmh, cos_mount_);
        ++n_valid_;
    } else {
        meas.valid = false;
        meas.speed_kmh = 0.0f;
    }
    meas.snr_db = last_.snr_db;
    return meas;
}

} // namespace mdf::drivers
