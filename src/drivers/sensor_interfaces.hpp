/*
 * sensor_interfaces.hpp - abstract interfaces for IMU, Doppler radar, and display.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "core/types.hpp"

namespace mdf::drivers {

class IImuSensor {
public:
    virtual ~IImuSensor() = default;

    IImuSensor(const IImuSensor&) = delete;
    IImuSensor& operator=(const IImuSensor&) = delete;
    IImuSensor(IImuSensor&&) = delete;
    IImuSensor& operator=(IImuSensor&&) = delete;

    [[nodiscard]] virtual bool init() noexcept = 0;
    /// Drains up to `out.size()` samples. Returns sample count, or std::nullopt on bus error.
    [[nodiscard]] virtual std::optional<size_t> readBatch(
        std::span<core::ImuRawSample> out) noexcept = 0;

    [[nodiscard]] virtual bool isHealthy() const noexcept = 0;
    [[nodiscard]] virtual uint32_t sampleCount() const noexcept = 0;
    [[nodiscard]] virtual uint32_t errorCount() const noexcept = 0;
    [[nodiscard]] virtual uint32_t overrunCount() const noexcept = 0;
    [[nodiscard]] virtual uint8_t address() const noexcept = 0;
    [[nodiscard]] virtual uint8_t whoAmI() const noexcept = 0;
    [[nodiscard]] virtual core::ImuScale scale() const noexcept = 0;

protected:
    IImuSensor() = default;
};

class IDopplerSensor {
public:
    virtual ~IDopplerSensor() = default;

    IDopplerSensor(const IDopplerSensor&) = delete;
    IDopplerSensor& operator=(const IDopplerSensor&) = delete;
    IDopplerSensor(IDopplerSensor&&) = delete;
    IDopplerSensor& operator=(IDopplerSensor&&) = delete;

    [[nodiscard]] virtual const char* sourceName() const noexcept = 0;
    [[nodiscard]] virtual bool init() noexcept = 0;
    virtual void pollFast(uint32_t now_ms) noexcept = 0;
    [[nodiscard]] virtual core::DopplerTickSample takeSample(uint32_t now_ms) noexcept = 0;

    [[nodiscard]] virtual bool isReady() const noexcept = 0;
    /// Runtime peripheral/sampler health (distinct from RF/byte signal presence isAlive()).
    [[nodiscard]] virtual bool isHealthy() const noexcept = 0;
    [[nodiscard]] virtual bool isAlive() const noexcept = 0;
    [[nodiscard]] virtual uint32_t faultCount() const noexcept = 0;

protected:
    IDopplerSensor() = default;
};

/// Abstract monochrome display consuming hardware-agnostic row-major 1-bpp frame buffers.
class IDisplay {
public:
    virtual ~IDisplay() = default;

    IDisplay(const IDisplay&) = delete;
    IDisplay& operator=(const IDisplay&) = delete;
    IDisplay(IDisplay&&) = delete;
    IDisplay& operator=(IDisplay&&) = delete;

    [[nodiscard]] virtual size_t frameBytes() const noexcept = 0;
    [[nodiscard]] virtual bool init() noexcept = 0;
    [[nodiscard]] virtual bool flush(
        std::span<const uint8_t, core::kDisplayFrameBytes> row_major_fb) noexcept = 0;
    [[nodiscard]] virtual uint32_t errorCount() const noexcept = 0;

protected:
    IDisplay() = default;
};

} // namespace mdf::drivers
