// Cortex-M4F startup and vector table. µBL starts the application as if from reset
// (VTOR at image base, clocks on HSI, all NVIC interrupts disabled).
#include <cstdint>

#include "arch/cortex_m/fault.hpp"
#include "arch/cortex_m/irq.hpp"
#include "cmsis_device.h"

extern "C" {
extern uint32_t _estack;
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;
extern void (*__preinit_array_start[])();
extern void (*__preinit_array_end[])();
extern void (*__init_array_start[])();
extern void (*__init_array_end[])();
int main();
[[noreturn]] void Reset_Handler();
void Default_Handler();
}

namespace {

void copy(uint32_t* dst, const uint32_t* end, const uint32_t* src)
{
    while (dst < end) *dst++ = *src++;
}

void zero(uint32_t* dst, const uint32_t* end)
{
    while (dst < end) *dst++ = 0U;
}

}  // namespace

extern "C" [[noreturn]] void Reset_Handler()
{
#if (__FPU_PRESENT == 1)
    SCB->CPACR |= (3UL << 20) | (3UL << 22);
    __DSB();
    __ISB();
#endif
    copy(&_sdata, &_edata, &_sidata);
    zero(&_sbss, &_ebss);

    airspeed::fault::check_previous();
    airspeed::irq::init();

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk;
    SCB->CCR |= SCB_CCR_DIV_0_TRP_Msk;

    for (auto f = __preinit_array_start; f < __preinit_array_end; f++) (*f)();
    for (auto f = __init_array_start; f < __init_array_end; f++) (*f)();
    main();
    NVIC_SystemReset();
}

extern "C" void Default_Handler()
{
    NVIC_SystemReset();
}

extern "C" void NMI_Handler() __attribute__((weak, alias("Default_Handler")));
extern "C" void SVC_Handler() __attribute__((weak, alias("Default_Handler")));
extern "C" void DebugMon_Handler() __attribute__((weak, alias("Default_Handler")));
extern "C" void PendSV_Handler() __attribute__((weak, alias("Default_Handler")));
extern "C" void SysTick_Handler() __attribute__((weak, alias("Default_Handler")));

using Vector = void (*)();

extern "C" __attribute__((section(".isr_vector"), used)) const Vector vector_table[16] = {
    reinterpret_cast<Vector>(&_estack),
    Reset_Handler,
    NMI_Handler,
    airspeed::fault::hard_fault_entry,
    airspeed::fault::mem_manage_entry,
    airspeed::fault::bus_fault_entry,
    airspeed::fault::usage_fault_entry,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    SVC_Handler,
    DebugMon_Handler,
    nullptr,
    PendSV_Handler,
    SysTick_Handler,
};

// No heap allocation: fail _sbrk so accidental malloc cannot collide with the stack.
extern "C" void* _sbrk(int) { return reinterpret_cast<void*>(-1); }
