/*
 * zephyr_msg_queue.hpp - type-safe RAII-aligned wrapper around Zephyr's k_msgq.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <zephyr/kernel.h>

namespace mdf::zephyr_rtos {

static_assert(!IS_ENABLED(CONFIG_SMP),
              "ZephyrMsgQueue::pushOverwriteOldest k_sched_lock requires uniprocessor build");

template <typename T, size_t Depth>
class ZephyrMsgQueue {
    static_assert(Depth >= 1U, "ZephyrMsgQueue Depth must be >= 1");
    static_assert(std::is_trivially_copyable_v<T>,
                  "ZephyrMsgQueue payload must be trivially copyable");

public:
    ZephyrMsgQueue() noexcept = default;

    ZephyrMsgQueue(const ZephyrMsgQueue&) = delete;
    ZephyrMsgQueue& operator=(const ZephyrMsgQueue&) = delete;
    ZephyrMsgQueue(ZephyrMsgQueue&&) = delete;
    ZephyrMsgQueue& operator=(ZephyrMsgQueue&&) = delete;

    void init() noexcept
    {
        k_msgq_init(&msgq_, reinterpret_cast<char*>(storage_.data()), sizeof(T),
                    static_cast<uint32_t>(Depth));
    }

    void pushOverwriteOldest(const T& item) noexcept
    {
        if (k_msgq_put(&msgq_, &item, K_NO_WAIT) != 0) {
            k_sched_lock();
            T stale{};
            (void)k_msgq_get(&msgq_, &stale, K_NO_WAIT);
            (void)k_msgq_put(&msgq_, &item, K_NO_WAIT);
            k_sched_unlock();
        }
    }

    [[nodiscard]] bool pop(T& out, k_timeout_t timeout) noexcept
    {
        return k_msgq_get(&msgq_, &out, timeout) == 0;
    }

private:
    alignas(alignof(T)) std::array<uint8_t, sizeof(T) * Depth> storage_{};
    struct k_msgq msgq_{};
};

} // namespace mdf::zephyr_rtos
