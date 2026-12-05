/*
 * filter.hpp - hardware-independent scalar filters and lock-free SPSC ring buffer.
 */
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace mdf::core {

inline constexpr float kPi = 3.14159265358979323846f;
inline constexpr float kTwoPi = 2.0f * kPi;
inline constexpr float kRadToDeg = 180.0f / kPi;
inline constexpr float kDegToRad = kPi / 180.0f;

[[nodiscard]] constexpr float clampValue(float v, float lo, float hi) noexcept
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

[[nodiscard]] constexpr float signValue(float v) noexcept
{
    return static_cast<float>((v > 0.0f) - (v < 0.0f));
}

[[nodiscard]] float median3(float a, float b, float c) noexcept;

/// Second-order Butterworth low-pass filter (transposed direct form II).
class BiquadLowPass {
public:
    BiquadLowPass() noexcept = default;
    BiquadLowPass(float fc_hz, float fs_hz) noexcept;

    void configure(float fc_hz, float fs_hz) noexcept;
    void reset(float steady_y = 0.0f) noexcept;

    [[nodiscard]] float step(float x) noexcept
    {
        const float y = b0_ * x + z1_;
        z1_ = b1_ * x - a1_ * y + z2_;
        z2_ = b2_ * x - a2_ * y;
        return y;
    }

private:
    float b0_{1.0f};
    float b1_{0.0f};
    float b2_{0.0f};
    float a1_{0.0f};
    float a2_{0.0f};
    float z1_{0.0f};
    float z2_{0.0f};
};

/// Single-producer / single-consumer wait-free ring buffer (suitable for ISR -> thread).
template <typename T, size_t Capacity>
class SpscRingBuffer {
    static_assert(std::is_trivially_copyable_v<T>,
                  "SpscRingBuffer element type must be trivially copyable for ISR safety");
    static_assert(Capacity >= 2 && (Capacity & (Capacity - 1)) == 0,
                  "SpscRingBuffer capacity must be a power of two >= 2");
    static_assert(std::atomic<size_t>::is_always_lock_free,
                  "std::atomic<size_t> must be lock-free on target architecture");

public:
    SpscRingBuffer() noexcept = default;

    SpscRingBuffer(const SpscRingBuffer&) = delete;
    SpscRingBuffer& operator=(const SpscRingBuffer&) = delete;
    SpscRingBuffer(SpscRingBuffer&&) = delete;
    SpscRingBuffer& operator=(SpscRingBuffer&&) = delete;

    [[nodiscard]] bool push(const T& item) noexcept
    {
        const size_t head = head_.load(std::memory_order_relaxed);
        const size_t next = (head + 1U) & kMask;
        if (next == tail_.load(std::memory_order_acquire)) {
            return false;
        }
        buf_[head] = item;
        head_.store(next, std::memory_order_release);
        return true;
    }

    [[nodiscard]] bool pop(T& item) noexcept
    {
        const size_t tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) {
            return false;
        }
        item = buf_[tail];
        tail_.store((tail + 1U) & kMask, std::memory_order_release);
        return true;
    }

    [[nodiscard]] bool empty() const noexcept
    {
        return tail_.load(std::memory_order_acquire) == head_.load(std::memory_order_acquire);
    }

    /// Precondition: only invoke when both producer (e.g. IRQ disabled) and consumer are stopped.
    void clear() noexcept
    {
        head_.store(0U, std::memory_order_relaxed);
        tail_.store(0U, std::memory_order_release);
    }

private:
    static constexpr size_t kMask = Capacity - 1U;

    std::array<T, Capacity> buf_{};
    std::atomic<size_t> head_{0U};
    std::atomic<size_t> tail_{0U};
};

} // namespace mdf::core
