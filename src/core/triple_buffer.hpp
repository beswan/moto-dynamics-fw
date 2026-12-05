/*
 * triple_buffer.hpp - lock-free SPSC 3-slot mailbox for latest-value handoff.
 */
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <type_traits>

namespace mdf::core {

/// Deterministic lock-free triple buffer (one producer thread, one consumer thread).
template <typename T>
class TripleBuffer {
    static_assert(std::is_trivially_copyable_v<T>,
                  "TripleBuffer payload must be trivially copyable");
    static_assert(std::atomic<uint8_t>::is_always_lock_free,
                  "TripleBuffer requires lock-free std::atomic<uint8_t>");

public:
    TripleBuffer() noexcept = default;

    TripleBuffer(const TripleBuffer&) = delete;
    TripleBuffer& operator=(const TripleBuffer&) = delete;
    TripleBuffer(TripleBuffer&&) = delete;
    TripleBuffer& operator=(TripleBuffer&&) = delete;

    /// Resets slot ownership indices. Caller must ensure producer and consumer are quiesced.
    void reset(const T& initial = T{}) noexcept
    {
        slots_.fill(initial);
        producer_idx_ = 0U;
        consumer_idx_ = 1U;
        shared_slot_.store(2U, std::memory_order_release);
    }

    [[nodiscard]] T& producerSlot() noexcept { return slots_[producer_idx_]; }

    void publish() noexcept
    {
        const uint8_t prev = shared_slot_.exchange(
            static_cast<uint8_t>(producer_idx_ | kReadyBit), std::memory_order_acq_rel);
        producer_idx_ = prev & kSlotMask;
    }

    [[nodiscard]] bool hasPending() const noexcept
    {
        return (shared_slot_.load(std::memory_order_acquire) & kReadyBit) != 0U;
    }

    [[nodiscard]] bool consume(T& out) noexcept
    {
        if (!hasPending()) {
            return false;
        }
        const uint8_t prev = shared_slot_.exchange(consumer_idx_, std::memory_order_acq_rel);
        consumer_idx_ = prev & kSlotMask;
        out = slots_[consumer_idx_];
        return true;
    }

private:
    static constexpr uint8_t kReadyBit = 0x80U;
    static constexpr uint8_t kSlotMask = 0x03U;

    std::array<T, 3> slots_{};
    uint8_t producer_idx_{0U};
    uint8_t consumer_idx_{1U};
    std::atomic<uint8_t> shared_slot_{2U};
};

} // namespace mdf::core
