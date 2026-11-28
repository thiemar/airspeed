// NVIC rate-group scheduler (mirrors sfwa/airlink and sfwa/airside).
// Group 0 runs inside the 1 kHz tick; groups 1..max_groups-1 each own a spare NVIC line
// pended by the tick (or by wake()) at descending priority.
#pragma once

#include <atomic>
#include <cstdint>

namespace airspeed::sched {

inline constexpr unsigned max_groups = 4;

enum class Deadline : uint8_t { hard, soft };

struct GroupConfig {
    const char* name = "";
    uint16_t divider = 1;       // tick divider (1 = 1 kHz, 2 = 500 Hz, 5 = 200 Hz, 100 = 10 Hz)
    uint8_t priority = 0;       // NVIC priority (lower number = higher priority)
    Deadline deadline = Deadline::hard;
    void (*fn)() = nullptr;
};

struct GroupStats {
    uint32_t runs = 0;
    uint32_t overruns = 0;
    uint32_t last_us = 0;
    uint32_t max_us = 0;
};

class Scheduler {
public:
    void reset();
    bool add(const GroupConfig& cfg);
    void start();
    void on_tick();
    void wake(unsigned g);
    void run_group(unsigned g);

    unsigned count() const { return count_; }
    const GroupConfig& config(unsigned g) const { return cfg_[g]; }
    GroupStats stats(unsigned g) const;
    bool hard_overrun() const { return hard_overrun_.load(std::memory_order_relaxed); }
    void reset_max();

private:
    struct Runtime {
        uint16_t countdown = 1;
        std::atomic<uint32_t> runs{0};
        std::atomic<uint32_t> overruns{0};
        std::atomic<uint32_t> release_cycles{0};
        std::atomic<uint32_t> last_us{0};
        std::atomic<uint32_t> max_us{0};
    };

    GroupConfig cfg_[max_groups]{};
    Runtime rt_[max_groups]{};
    unsigned count_ = 0;
    bool started_ = false;
    std::atomic<bool> hard_overrun_{false};
};

Scheduler& scheduler();

// Implemented by arch/cortex_m/sched_backend.cpp (or chip/host/platform.cpp on host).
namespace backend {
void attach(unsigned g, uint8_t priority);
void pend(unsigned g);
bool busy(unsigned g);
uint32_t cycles();
uint32_t cycles_per_us();
}  // namespace backend

}  // namespace airspeed::sched
