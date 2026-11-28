// Cortex-M fault capture retained in .noinit RAM across reset.
#pragma once

#include <cstdint>

namespace airspeed::fault {

struct Record {
    uint32_t magic;
    uint32_t type;    // 3=HardFault, 4=MemManage, 5=BusFault, 6=UsageFault
    uint32_t pc;
    uint32_t lr;
    uint32_t psr;
    uint32_t sp;
    uint32_t cfsr;
    uint32_t hfsr;
    uint32_t mmfar;
    uint32_t bfar;
    uint32_t count;
};

void check_previous();
const Record* last();

extern "C" {
void hard_fault_entry();
void mem_manage_entry();
void bus_fault_entry();
void usage_fault_entry();
}

}  // namespace airspeed::fault
