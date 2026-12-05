/*
 * control_coordinator.hpp - hardware- and RTOS-independent 1 kHz / 100 Hz / 10 Hz
 * control scheduling and watchdog liveness coordinator.
 */
#pragma once

#include <array>
#include <cstdint>

#include "app/dynamics.hpp"
#include "app/fault_supervisor.hpp"
#include "app/imu_decimator.hpp"
#include "app/render.hpp"
#include "app/speed_tracker.hpp"
#include "drivers/sensor_interfaces.hpp"
#include "hal/interfaces.hpp"

namespace mdf::app {

struct DisplaySnapshot {
    DynamicsOutput dyn{};
    SpeedSnapshot speed{};
    RenderStatus status{};
    uint32_t timestamp_ms{0U};
    float last_snr_db{0.0f};
    uint32_t fault_count{0U};
};

class ISnapshotPublisher {
public:
    virtual ~ISnapshotPublisher() = default;

    ISnapshotPublisher(const ISnapshotPublisher&) = delete;
    ISnapshotPublisher& operator=(const ISnapshotPublisher&) = delete;
    ISnapshotPublisher(ISnapshotPublisher&&) = delete;
    ISnapshotPublisher& operator=(ISnapshotPublisher&&) = delete;

    virtual void publish(const DisplaySnapshot& snap) noexcept = 0;

protected:
    ISnapshotPublisher() = default;
};

struct ControlConfig {
    uint32_t control_div{10U};
    uint32_t update_period_ms{100U};
    uint32_t display_alive_timeout_ms{1000U};
    uint32_t imu_stale_ms{250U};
    size_t imu_batch_size{8U};
    ImuDecimator::AxisMap imu_axis_map{{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};
    DynamicsConfig dynamics_cfg{};
    SpeedConfig speed_cfg{};
    SupervisionConfig supervision_cfg{};
};

class ControlCoordinator {
public:
    static constexpr size_t kMaxImuBatchCapacity = 16U;

    ControlCoordinator(drivers::IImuSensor& imu, drivers::IDopplerSensor& doppler,
                       hal::IWatchdog& watchdog, hal::IStatusLed& led,
                       ISnapshotPublisher& publisher, const ControlConfig& cfg) noexcept;

    ControlCoordinator(const ControlCoordinator&) = delete;
    ControlCoordinator& operator=(const ControlCoordinator&) = delete;
    ControlCoordinator(ControlCoordinator&&) = delete;
    ControlCoordinator& operator=(ControlCoordinator&&) = delete;

    void reset() noexcept;

    /// Executes one 1 kHz control tick using caller-measured elapsed time.
    void stepTick(uint32_t now_ms, uint32_t step_us, uint32_t display_alive_ms,
                  uint32_t display_fault_count = 0U) noexcept;

    [[nodiscard]] const DynamicsEstimator& dynamics() const noexcept { return dynamics_; }
    [[nodiscard]] const SpeedTracker& speedTracker() const noexcept { return speed_tracker_; }
    [[nodiscard]] const ImuDecimator& decimator() const noexcept { return decimator_; }
    [[nodiscard]] const FaultSupervisor& supervisor() const noexcept { return supervisor_; }

private:
    [[nodiscard]] bool isImuDataFresh(uint32_t now_ms) const noexcept;
    void drainImuAndPollDoppler(uint32_t now_ms) noexcept;
    void stepAttitudeEstimator(uint32_t now_ms) noexcept;
    void stepTelemetryAndSpeed(uint32_t now_ms) noexcept;

    drivers::IImuSensor& imu_;
    drivers::IDopplerSensor& doppler_;
    hal::IWatchdog& watchdog_;
    ISnapshotPublisher& publisher_;
    ControlConfig cfg_;

    ImuDecimator decimator_;
    DynamicsEstimator dynamics_;
    SpeedTracker speed_tracker_;
    FaultSupervisor supervisor_;

    std::array<core::ImuRawSample, kMaxImuBatchCapacity> raw_batch_{};
    uint32_t sub_tick_{0U};
    uint32_t ctrl_accum_us_{0U};
    bool ctrl_started_{false};
    bool imu_sample_seen_{false};
    bool imu_clock_started_{false};
    uint32_t imu_window_start_ms_{0U};
    uint32_t last_imu_sample_ms_{0U};
    bool update_started_{false};
    uint32_t last_update_ms_{0U};
    uint32_t heartbeat_toggle_{0U};
};

} // namespace mdf::app
