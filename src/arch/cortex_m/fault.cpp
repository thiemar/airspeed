#include "arch/cortex_m/fault.hpp"

#include "cmsis_device.h"

namespace airspeed::fault {

namespace {

constexpr uint32_t magic_value = 0xFA017EC0U;
__attribute__((section(".noinit"))) Record retained;
Record previous;
bool have_previous = false;

}  // namespace

extern "C" [[noreturn]] __attribute__((used)) void fault_record(const uint32_t* frame, uint32_t type)
{
    const uint32_t count = retained.magic == magic_value ? retained.count + 1U : 1U;
    retained = Record{magic_value, type, frame[6], frame[5], frame[7],
                      reinterpret_cast<uint32_t>(frame), SCB->CFSR, SCB->HFSR,
                      SCB->MMFAR, SCB->BFAR, count};
    __DSB();
    NVIC_SystemReset();
}

#define AIRSPEED_FAULT_ENTRY(name, type)                                                             \
    extern "C" __attribute__((naked)) void name()                                                    \
    {                                                                                                \
        __asm volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n mov r1, #" #type "\n"  \
                       " b fault_record\n");                                                         \
    }

AIRSPEED_FAULT_ENTRY(hard_fault_entry, 3)
AIRSPEED_FAULT_ENTRY(mem_manage_entry, 4)
AIRSPEED_FAULT_ENTRY(bus_fault_entry, 5)
AIRSPEED_FAULT_ENTRY(usage_fault_entry, 6)

void check_previous()
{
    if (retained.magic == magic_value && retained.type != 0U) {
        previous = retained;
        have_previous = true;
        retained.type = 0U;
    } else if (retained.magic != magic_value) {
        retained = Record{magic_value, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    }
}

const Record* last() { return have_previous ? &previous : nullptr; }

}  // namespace airspeed::fault

extern "C" [[noreturn]] __attribute__((used, noinline)) void __assert_func(const char*, int, const char*, const char*)
{
    __builtin_trap();
}
