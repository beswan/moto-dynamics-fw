/*
 * sensor_interfaces.hpp - abstract interfaces for IMU, Doppler radar, and display.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace mdf::drivers {

struct ImuRawSample {
    std::array<int16_t, 3> gyro{};
    std::array<int16_t, 3> accel{};
};

struct RadarMeasurement {
    float speed_kmh{0.0f};
    bool valid{false};
    float snr_db{0.0f};
    uint32_t t_ms{0U};
};

struct DopplerTickSample {
    bool has_sample{false};
    RadarMeasurement measurement{};
};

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
        std::span<ImuRawSample> out) noexcept = 0;

    [[nodiscard]] virtual bool isHealthy() const noexcept = 0;
    virtual void markUnhealthy() noexcept = 0;
    [[nodiscard]] virtual uint32_t errorCount() const noexcept = 0;
    [[nodiscard]] virtual uint8_t address() const noexcept = 0;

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
    [[nodiscard]] virtual DopplerTickSample takeSample(uint32_t now_ms) noexcept = 0;

    [[nodiscard]] virtual bool isReady() const noexcept = 0;
    [[nodiscard]] virtual bool isAlive() const noexcept = 0;
    [[nodiscard]] virtual uint32_t lateCount() const noexcept = 0;

protected:
    IDopplerSensor() = default;
};

class IDisplay {
public:
    static constexpr size_t kFrameBufferBytes = 1024U;

    virtual ~IDisplay() = default;

    IDisplay(const IDisplay&) = delete;
    IDisplay& operator=(const IDisplay&) = delete;
    IDisplay(IDisplay&&) = delete;
    IDisplay& operator=(IDisplay&&) = delete;

    [[nodiscard]] virtual bool init() noexcept = 0;
    [[nodiscard]] virtual bool flush(std::span<const uint8_t, kFrameBufferBytes> fb) noexcept = 0;
    virtual void invalidateCache() noexcept = 0;

protected:
    IDisplay() = default;
};

} // namespace mdf::drivers
