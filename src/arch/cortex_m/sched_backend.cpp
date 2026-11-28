// Rate groups on the NVIC: each group > 0 owns one unused peripheral IRQ line.
#include "arch/cortex_m/irq.hpp"
#include "chip/stm32f3/chip.hpp"
#include "core/scheduler.hpp"

namespace airspeed::sched::backend {

namespace {

template <unsigned G>
void group_isr()
{
    scheduler().run_group(G);
}

constexpr irq::Handler handlers[max_groups] = {
    nullptr,
    group_isr<1>,
    group_isr<2>,
    group_isr<3>,
};

uint32_t cycles_us = 1;

}  // namespace

void attach(unsigned g, uint8_t priority)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    cycles_us = SystemCoreClock / 1000000U;
    irq::attach(chip::sched_irqs[g - 1U], handlers[g], priority);
}

void pend(unsigned g)
{
    NVIC_SetPendingIRQ(static_cast<IRQn_Type>(chip::sched_irqs[g - 1U]));
}

bool busy(unsigned g)
{
    const auto n = static_cast<IRQn_Type>(chip::sched_irqs[g - 1U]);
    return NVIC_GetPendingIRQ(n) != 0 || NVIC_GetActive(n) != 0;
}

uint32_t cycles() { return DWT->CYCCNT; }
uint32_t cycles_per_us() { return cycles_us; }

}  // namespace airspeed::sched::backend
