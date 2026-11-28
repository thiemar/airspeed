// STM32F302 clock tree: 8 MHz active XO oscillator (HSE bypass) * 9 = 72 MHz SYSCLK,
// HCLK = 72 MHz, PCLK1 = 36 MHz (APB1 timers = 72 MHz), PCLK2 = 72 MHz (APB2 timers = 72 MHz).
// Falls back cleanly to HSI/2 * 16 = 64 MHz (PCLK1 = 32 MHz) if HSE fails to start.
#include "chip/stm32f3/chip.hpp"

extern uint32_t SystemCoreClock;

namespace airspeed::stm32f3::clock {

namespace {

uint32_t g_sysclk = 8000000U;
uint32_t g_pclk1  = 8000000U;
uint32_t g_pclk2  = 8000000U;
bool g_hse_ok     = false;

bool wait_mask(volatile uint32_t& reg, uint32_t mask, uint32_t expect, uint32_t limit = 500000U)
{
    while ((reg & mask) != expect) {
        if (limit-- == 0U) return false;
    }
    return true;
}

}  // namespace

void init(const ClockConfig& c)
{
    // Return to HSI safely in case we started without a fresh reset.
    RCC->CR |= RCC_CR_HSION;
    (void)wait_mask(RCC->CR, RCC_CR_HSIRDY, RCC_CR_HSIRDY);
    RCC->CFGR &= ~RCC_CFGR_SW;
    (void)wait_mask(RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_HSI);
    RCC->CR &= ~(RCC_CR_PLLON | RCC_CR_HSEON);
    (void)wait_mask(RCC->CR, RCC_CR_PLLRDY | RCC_CR_HSERDY, 0U);
    RCC->CR &= ~RCC_CR_HSEBYP;

    bool hse_ready = false;
    if (c.hse_hz != 0U) {
        if (c.hse_bypass) {
            RCC->CR |= RCC_CR_HSEBYP;  // writable only while HSEON == 0
        }
        RCC->CR |= RCC_CR_HSEON;
        hse_ready = wait_mask(RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY);
        if (!hse_ready) {
            RCC->CR &= ~(RCC_CR_HSEON | RCC_CR_HSEBYP);
        }
    }

    // 2 Flash wait states + prefetch buffer (required for 48 < SYSCLK <= 72 MHz).
    FLASH->ACR = FLASH_ACR_PRFTBE | (2U << FLASH_ACR_LATENCY_Pos);

    uint32_t pll_cfgr = RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PPRE2_DIV1;
    if (hse_ready) {
        const uint32_t prediv = (c.prediv >= 1U && c.prediv <= 16U) ? c.prediv : 1U;
        const uint32_t mul = (c.pll_mul >= 2U && c.pll_mul <= 16U) ? c.pll_mul : 9U;
        RCC->CFGR2 = (RCC->CFGR2 & ~RCC_CFGR2_PREDIV) | (prediv - 1U);
        pll_cfgr |= RCC_CFGR_PLLSRC_HSE_PREDIV | ((mul - 2U) << RCC_CFGR_PLLMUL_Pos);
        g_sysclk = (c.hse_hz / prediv) * mul;
        g_hse_ok = true;
    } else {
        // Fallback: HSI/2 (4 MHz) * 16 = 64 MHz.
        pll_cfgr |= RCC_CFGR_PLLSRC_HSI_DIV2 | ((16U - 2U) << RCC_CFGR_PLLMUL_Pos);
        g_sysclk = 64000000U;
        g_hse_ok = false;
    }

    RCC->CFGR = pll_cfgr;
    RCC->CR |= RCC_CR_PLLON;
    (void)wait_mask(RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY);

    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    (void)wait_mask(RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL);

    g_pclk1 = g_sysclk / 2U;
    g_pclk2 = g_sysclk;
    SystemCoreClock = g_sysclk;
}

uint32_t sysclk_hz()   { return g_sysclk; }
uint32_t hclk_hz()     { return g_sysclk; }
uint32_t pclk1_hz()    { return g_pclk1; }
uint32_t pclk2_hz()    { return g_pclk2; }
uint32_t tim_apb1_hz() { return g_pclk1 * 2U; }
uint32_t tim_apb2_hz() { return g_pclk2; }
bool hse_active()      { return g_hse_ok; }

}  // namespace airspeed::stm32f3::clock
