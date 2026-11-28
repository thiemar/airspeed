// Lock-free single-producer, single-consumer ring buffer.
// Safe across NVIC preemption on Cortex-M and across threads on host:
// the producer owns head_, the consumer owns tail_.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace airspeed {

template <typename T, size_t Capacity>
class SpscRing {
    static_assert(Capacity >= 2 && (Capacity & (Capacity - 1)) == 0,
                  "Capacity must be a power of two >= 2");

public:
    bool push(const T& item)
    {
        const size_t h = head_.load(std::memory_order_relaxed);
        const size_t next = (h + 1U) & mask;
        if (next == tail_.load(std::memory_order_acquire)) return false;
        buf_[h] = item;
        head_.store(next, std::memory_order_release);
        return true;
    }

    bool pop(T& out)
    {
        const size_t t = tail_.load(std::memory_order_relaxed);
        if (t == head_.load(std::memory_order_acquire)) return false;
        out = buf_[t];
        tail_.store((t + 1U) & mask, std::memory_order_release);
        return true;
    }

    size_t size() const
    {
        return (head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_acquire)) & mask;
    }

    size_t free() const { return capacity() - size(); }
    bool empty() const
    {
        return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire);
    }
    void clear()
    {
        tail_.store(head_.load(std::memory_order_acquire), std::memory_order_release);
    }
    static constexpr size_t capacity() { return Capacity - 1U; }

private:
    static constexpr size_t mask = Capacity - 1U;
    T buf_[Capacity]{};
    std::atomic<size_t> head_{0};
    std::atomic<size_t> tail_{0};
};

}  // namespace airspeed
