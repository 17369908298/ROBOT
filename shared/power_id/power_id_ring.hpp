#pragma once

/**
 * @file power_id_ring.hpp
 * @brief 静态内存单生产者单消费者（SPSC）无锁环形缓冲，用于 1 kHz 实时热路径零阻塞入队。
 */

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace Sentry::PowerId
{

template <typename T, size_t Capacity> class SpscRing
{
    static_assert(Capacity >= 2U, "SpscRing capacity must be >= 2");
    static_assert((Capacity & (Capacity - 1U)) == 0U, "SpscRing capacity must be power of 2");

  public:
    static constexpr size_t kMask = Capacity - 1U;
    static constexpr size_t kCapacity = Capacity;

    /** @brief 生产者调用：O(1) 无阻塞写入；环满时丢弃新帧并递增丢帧计数。 */
    bool push(const T &item) noexcept
    {
        const uint32_t head = head_.load(std::memory_order_relaxed);
        const uint32_t tail = tail_.load(std::memory_order_acquire);
        if ((head - tail) >= static_cast<uint32_t>(Capacity))
        {
            const uint32_t prev = dropped_.load(std::memory_order_relaxed);
            dropped_.store(prev + 1U, std::memory_order_relaxed);
            return false;
        }
        buffer_[head & kMask] = item;
        head_.store(head + 1U, std::memory_order_release);
        return true;
    }

    /** @brief 消费者调用：仅预览队首元素但不出队，空时返回 false。 */
    bool peek(T &out) const noexcept
    {
        const uint32_t tail = tail_.load(std::memory_order_relaxed);
        const uint32_t head = head_.load(std::memory_order_acquire);
        if (head == tail)
            return false;
        out = buffer_[tail & kMask];
        return true;
    }

    /** @brief 消费者调用：弹出队首元素，空时返回 false。 */
    bool pop(T &out) noexcept
    {
        const uint32_t tail = tail_.load(std::memory_order_relaxed);
        const uint32_t head = head_.load(std::memory_order_acquire);
        if (head == tail)
            return false;
        out = buffer_[tail & kMask];
        tail_.store(tail + 1U, std::memory_order_release);
        return true;
    }

    /** @brief 消费者调用：丢弃已确认发送的队首元素。 */
    bool consume() noexcept
    {
        const uint32_t tail = tail_.load(std::memory_order_relaxed);
        const uint32_t head = head_.load(std::memory_order_acquire);
        if (head == tail)
            return false;
        tail_.store(tail + 1U, std::memory_order_release);
        return true;
    }

    /** @brief 清空环形缓冲（仅在确认无并发访问时调用）。 */
    void reset() noexcept
    {
        head_.store(0U, std::memory_order_relaxed);
        tail_.store(0U, std::memory_order_relaxed);
        dropped_.store(0U, std::memory_order_relaxed);
    }

    uint32_t size() const noexcept
    {
        const uint32_t head = head_.load(std::memory_order_acquire);
        const uint32_t tail = tail_.load(std::memory_order_acquire);
        return head - tail;
    }

    bool empty() const noexcept { return size() == 0U; }

    uint32_t dropped() const noexcept { return dropped_.load(std::memory_order_relaxed); }

  private:
    T buffer_[Capacity]{};
    std::atomic<uint32_t> head_{0U};
    std::atomic<uint32_t> tail_{0U};
    std::atomic<uint32_t> dropped_{0U};
};

} // namespace Sentry::PowerId
