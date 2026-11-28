// STM32F302 internal flash driver (2 KiB pages, 16-bit half-word programming) for config storage.
#include "chip/stm32f3/peripherals.hpp"

#include <cstring>

namespace airspeed::stm32f3 {

namespace {

constexpr uint32_t flash_key1 = 0x45670123U;
constexpr uint32_t flash_key2 = 0xCDEF89ABU;
constexpr uint32_t flash_err_mask = FLASH_SR_PGERR | FLASH_SR_WRPERR;

bool wait_ready()
{
    uint32_t limit = 2000000U;
    while (FLASH->SR & FLASH_SR_BSY) {
        if (limit-- == 0U) return false;
    }
    return true;
}

bool unlock()
{
    if (FLASH->CR & FLASH_CR_LOCK) {
        FLASH->KEYR = flash_key1;
        FLASH->KEYR = flash_key2;
    }
    return (FLASH->CR & FLASH_CR_LOCK) == 0U;
}

void lock() { FLASH->CR |= FLASH_CR_LOCK; }

}  // namespace

InternalFlash::InternalFlash(uint32_t base_addr, size_t page_count)
    : base_addr_(base_addr), pages_(page_count)
{}

bool InternalFlash::read(size_t page, size_t offset, uint8_t* out, size_t n) const
{
    if (page >= pages_ || offset + n > page_size()) return false;
    const auto* src = reinterpret_cast<const uint8_t*>(base_addr_ + page * page_size() + offset);
    std::memcpy(out, src, n);
    return true;
}

bool InternalFlash::erase_page(size_t page)
{
    if (page >= pages_) return false;
    if (!wait_ready() || !unlock()) return false;

    FLASH->SR = flash_err_mask | FLASH_SR_EOP;
    FLASH->CR = FLASH_CR_PER;
    FLASH->AR = base_addr_ + static_cast<uint32_t>(page * page_size());
    FLASH->CR = FLASH_CR_PER | FLASH_CR_STRT;

    const bool ok = wait_ready() && ((FLASH->SR & flash_err_mask) == 0U);
    FLASH->SR = flash_err_mask | FLASH_SR_EOP;
    FLASH->CR = 0U;
    lock();
    return ok;
}

bool InternalFlash::program(size_t page, size_t offset, const uint8_t* data, size_t n)
{
    if (page >= pages_ || (offset & 1U) != 0U || offset + n > page_size()) return false;
    if (!wait_ready() || !unlock()) return false;

    FLASH->SR = flash_err_mask | FLASH_SR_EOP;
    FLASH->CR = FLASH_CR_PG;

    bool ok = true;
    const uint32_t addr0 = base_addr_ + static_cast<uint32_t>(page * page_size() + offset);
    for (size_t i = 0; i < n; i += 2U) {
        const uint8_t b0 = data[i];
        const uint8_t b1 = (i + 1U < n) ? data[i + 1U] : 0xFFU;
        const uint16_t hw = static_cast<uint16_t>(b0) | static_cast<uint16_t>(static_cast<uint16_t>(b1) << 8);
        *reinterpret_cast<volatile uint16_t*>(addr0 + static_cast<uint32_t>(i)) = hw;
        __DSB();
        if (!wait_ready() || (FLASH->SR & flash_err_mask) != 0U) {
            ok = false;
            break;
        }
    }

    FLASH->SR = flash_err_mask | FLASH_SR_EOP;
    FLASH->CR = 0U;
    lock();
    return ok;
}

}  // namespace airspeed::stm32f3
