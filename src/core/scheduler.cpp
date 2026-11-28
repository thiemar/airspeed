#include "core/scheduler.hpp"

namespace airspeed::sched {

namespace {
Scheduler g_scheduler;
}

Scheduler& scheduler() { return g_scheduler; }

void Scheduler::reset()
{
    count_ = 0;
    started_ = false;
    hard_overrun_.store(false, std::memory_order_relaxed);
    for (unsigned i = 0; i < max_groups; i++) {
        cfg_[i] = GroupConfig{};
        rt_[i].countdown = 1;
        rt_[i].runs.store(0, std::memory_order_relaxed);
        rt_[i].overruns.store(0, std::memory_order_relaxed);
        rt_[i].release_cycles.store(0, std::memory_order_relaxed);
        rt_[i].last_us.store(0, std::memory_order_relaxed);
        rt_[i].max_us.store(0, std::memory_order_relaxed);
    }
}

bool Scheduler::add(const GroupConfig& cfg)
{
    if (started_ || count_ >= max_groups || cfg.divider == 0 || cfg.fn == nullptr) return false;
    cfg_[count_] = cfg;
    rt_[count_].countdown = 1;
    count_++;
    return true;
}

void Scheduler::start()
{
    for (unsigned g = 1; g < count_; g++) {
        backend::attach(g, cfg_[g].priority);
    }
    started_ = true;
}

void Scheduler::on_tick()
{
    if (!started_) return;
    const uint32_t now = backend::cycles();

    for (unsigned g = 1; g < count_; g++) {
        if (--rt_[g].countdown > 0) continue;
        rt_[g].countdown = cfg_[g].divider;
        if (backend::busy(g)) {
            rt_[g].overruns.fetch_add(1, std::memory_order_relaxed);
            if (cfg_[g].deadline == Deadline::hard) {
                hard_overrun_.store(true, std::memory_order_relaxed);
            }
            continue;
        }
        rt_[g].release_cycles.store(now, std::memory_order_relaxed);
        backend::pend(g);
    }

    if (count_ > 0) {
        if (--rt_[0].countdown == 0) {
            rt_[0].countdown = cfg_[0].divider;
            rt_[0].release_cycles.store(now, std::memory_order_relaxed);
            run_group(0);
        }
    }
}

void Scheduler::wake(unsigned g)
{
    if (!started_ || g == 0 || g >= count_) return;
    if (!backend::busy(g)) {
        rt_[g].release_cycles.store(backend::cycles(), std::memory_order_relaxed);
    }
    backend::pend(g);
}

void Scheduler::run_group(unsigned g)
{
    if (g >= count_ || cfg_[g].fn == nullptr) return;
    const uint32_t start = rt_[g].release_cycles.load(std::memory_order_relaxed);
    cfg_[g].fn();
    const uint32_t elapsed = backend::cycles() - start;
    const uint32_t cpu = backend::cycles_per_us();
    const uint32_t us = cpu > 0 ? elapsed / cpu : 0;
    rt_[g].runs.fetch_add(1, std::memory_order_relaxed);
    rt_[g].last_us.store(us, std::memory_order_relaxed);
    uint32_t prev = rt_[g].max_us.load(std::memory_order_relaxed);
    while (us > prev && !rt_[g].max_us.compare_exchange_weak(prev, us, std::memory_order_relaxed)) {
    }
}

GroupStats Scheduler::stats(unsigned g) const
{
    if (g >= count_) return GroupStats{};
    return GroupStats{
        rt_[g].runs.load(std::memory_order_relaxed),
        rt_[g].overruns.load(std::memory_order_relaxed),
        rt_[g].last_us.load(std::memory_order_relaxed),
        rt_[g].max_us.load(std::memory_order_relaxed),
    };
}

void Scheduler::reset_max()
{
    for (unsigned g = 0; g < count_; g++) {
        rt_[g].max_us.store(0, std::memory_order_relaxed);
    }
}

}  // namespace airspeed::sched
