#include "app/telemetry.hpp"

#include <cstdio>

namespace mdf::app {

size_t TelemetryFormatter::formatCsvLine(std::span<char> out, uint32_t now_ms,
                                         const SpeedSnapshot& spd, const DynamicsOutput& dyn,
                                         float snr_db) noexcept
{
    if (out.empty()) {
        return 0U;
    }
    const int n = std::snprintf(
        out.data(), out.size(),
        "%lu,%.1f,%d,%.1f,%.1f,%.1f,%.3f,%.3f,%.1f\n",
        static_cast<unsigned long>(now_ms),
        static_cast<double>(spd.speed_kmh),
        spd.valid ? 1 : 0,
        static_cast<double>(dyn.roll_deg),
        static_cast<double>(dyn.pitch_deg),
        static_cast<double>(dyn.yaw_rate_dps),
        static_cast<double>(dyn.g_long),
        static_cast<double>(dyn.g_lat),
        static_cast<double>(snr_db));
    if (n < 0) {
        out[0] = '\0';
        return 0U;
    }
    const size_t written = static_cast<size_t>(n);
    return (written < out.size()) ? written : (out.size() - 1U);
}

} // namespace mdf::app
