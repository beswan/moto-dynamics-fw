/*
 * telemetry.hpp - formats 10 Hz CSV telemetry lines.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "app/dynamics.hpp"
#include "app/speed_tracker.hpp"

namespace mdf::app {

class TelemetryFormatter {
public:
    static size_t formatCsvLine(std::span<char> out, uint32_t now_ms, const SpeedSnapshot& spd,
                                const DynamicsOutput& dyn, float snr_db) noexcept;
};

} // namespace mdf::app
