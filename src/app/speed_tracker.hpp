/*
 * speed_tracker.hpp - alpha-beta speed tracker with zero-lag median-of-3 spike rejection.
 */
#pragma once

#include <array>
#include <cstdint>

#include "core/types.hpp"

namespace mdf::app {

struct SpeedConfig {
    float snap_kmh{1.0f};        // below this the bike is considered stopped
    float hold_ms{500.0f};       // how long a lost signal is bridged
    float settle_kmh{3.0f};      // after hold: slow enough to assume stopped
    float tau_s{0.20f};          // tracker time constant
    float max_accel_mps2{12.0f}; // innovation gate
};

struct SpeedSnapshot {
    float speed_kmh{0.0f};
    bool valid{false};
    bool stationary{false};
};

class SpeedTracker {
public:
    explicit SpeedTracker(const SpeedConfig& cfg = {}) noexcept;

    void configure(const SpeedConfig& cfg) noexcept;
    void reset() noexcept;

    /// Called at the 10 Hz update rate. Pass nullptr when no new valid measurement arrived.
    void update(const core::RadarMeasurement* meas, bool sensor_alive, uint32_t now_ms,
                float dt_s) noexcept;

    [[nodiscard]] SpeedSnapshot snapshot() const noexcept
    {
        return SpeedSnapshot{speed_kmh_, valid_, stationary_};
    }

    [[nodiscard]] float speedKmh() const noexcept { return speed_kmh_; }
    [[nodiscard]] bool isValid() const noexcept { return valid_; }
    [[nodiscard]] bool isStationary() const noexcept { return stationary_; }
    [[nodiscard]] uint32_t rejectedCount() const noexcept { return n_rejected_; }

private:
    SpeedConfig cfg_{};
    float speed_kmh_{0.0f};
    float accel_mps2_{0.0f};
    bool valid_{false};
    bool stationary_{false};
    std::array<float, 3> hist_{};
    int hist_n_{0};
    uint32_t last_valid_ms_{0U};
    uint32_t n_rejected_{0U};
    bool initialized_{false};
};

} // namespace mdf::app
