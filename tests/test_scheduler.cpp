#include "check.hpp"

#include "core/scheduler.hpp"

namespace airspeed::host {
void set_time_us(uint64_t t);
void advance_us(uint64_t dt);
void set_group_busy(unsigned g, bool b);
void set_auto_run_groups(bool enable);
void drain_pending_groups();
}  // namespace airspeed::host

namespace {

int g_runs[4]{};

void fn0() { g_runs[0]++; airspeed::host::advance_us(10); }
void fn1() { g_runs[1]++; airspeed::host::advance_us(50); }
void fn2() { g_runs[2]++; airspeed::host::advance_us(20); }
void fn3() { g_runs[3]++; airspeed::host::advance_us(100); }

void test_rate_groups_and_overruns()
{
    using namespace airspeed;

    for (int& r : g_runs) r = 0;
    host::set_time_us(0);
    host::set_auto_run_groups(true);

    auto& s = sched::scheduler();
    s.reset();
    CHECK(s.add({"tick",   1,   3, sched::Deadline::hard, fn0}));
    CHECK(s.add({"sensor", 2,   4, sched::Deadline::hard, fn1}));
    CHECK(s.add({"can",    5,   6, sched::Deadline::hard, fn2}));
    CHECK(s.add({"status", 100, 8, sched::Deadline::soft, fn3}));
    CHECK(!s.add({"extra", 1,   9, sched::Deadline::soft, fn3}));  // max_groups = 4
    s.start();

    for (int i = 0; i < 100; i++) {
        host::advance_us(1000);
        s.on_tick();
    }
    CHECK(g_runs[0] == 100);
    CHECK(g_runs[1] == 50);
    CHECK(g_runs[2] == 20);
    CHECK(g_runs[3] == 1);
    CHECK(!s.hard_overrun());
    CHECK(s.stats(1).max_us >= 50U);

    // Explicit wake() runs group 2 immediately.
    s.wake(2);
    CHECK(g_runs[2] == 21);

    // Soft overrun does not latch hard_overrun; hard overrun does.
    host::set_group_busy(3, true);
    for (int i = 0; i < 100; i++) s.on_tick();
    CHECK(s.stats(3).overruns == 1U);
    CHECK(!s.hard_overrun());
    host::set_group_busy(3, false);

    host::set_group_busy(1, true);
    s.on_tick();
    s.on_tick();
    CHECK(s.stats(1).overruns >= 1U);
    CHECK(s.hard_overrun());
    host::set_group_busy(1, false);
}

}  // namespace

TEST_MAIN({
    test_rate_groups_and_overruns();
})
