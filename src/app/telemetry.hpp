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
    /// Formats a CSV telemetry line. Returns true if the full line fit into `out` (written_out updated).
    [[nodiscard]] static bool formatCsvLine(std::span<char> out, uint32_t now_ms,
                                            const SpeedSnapshot& spd, const DynamicsOutput& dyn,
                                            float snr_db, size_t* written_out = nullptr) noexcept;
};

} // namespace mdf::app
