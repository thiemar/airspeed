// STM32F302 SPI master driver (8-bit FIFO mode, CPOL=0 CPHA=0, software NSS).
#include "chip/stm32f3/peripherals.hpp"
#include "hal/platform.hpp"

namespace airspeed::stm32f3 {

namespace {

uint32_t compute_br(uint32_t pclk, uint32_t max_hz)
{
    for (uint32_t br = 0; br < 7U; br++) {
        if ((pclk >> (br + 1U)) <= max_hz) return br;
    }
    return 7U;
}

void enable_and_reset_spi(SPI_TypeDef* reg)
{
    if (reg == SPI2) {
        RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;
        (void)RCC->APB1ENR;
        RCC->APB1RSTR |= RCC_APB1RSTR_SPI2RST;
        RCC->APB1RSTR &= ~RCC_APB1RSTR_SPI2RST;
    } else if (reg == SPI3) {
        RCC->APB1ENR |= RCC_APB1ENR_SPI3EN;
        (void)RCC->APB1ENR;
        RCC->APB1RSTR |= RCC_APB1RSTR_SPI3RST;
        RCC->APB1RSTR &= ~RCC_APB1RSTR_SPI3RST;
    }
}

}  // namespace

SpiMaster::SpiMaster(SPI_TypeDef* reg, Pin sck, Pin miso, Pin cs, uint32_t max_hz,
                     uint32_t cs_setup_us, uint32_t min_gap_us)
    : reg_(reg), sck_(sck), miso_(miso), cs_(cs), max_hz_(max_hz),
      cs_setup_us_(cs_setup_us), min_gap_us_(min_gap_us)
{}

void SpiMaster::configure_peripheral()
{
    enable_and_reset_spi(reg_);

    // 8-bit data frames (DS=7), RXNE threshold = 1 byte (FRXTH=1), software slave select (SSM|SSI).
    // CPOL=0, CPHA=0 (SPI Mode 0), MSB first.
    reg_->CR1 = 0U;
    reg_->CR2 = (7U << SPI_CR2_DS_Pos) | SPI_CR2_FRXTH;
    const uint32_t br = compute_br(clock::pclk1_hz(), max_hz_);
    reg_->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | (br << SPI_CR1_BR_Pos);
    reg_->CR1 |= SPI_CR1_SPE;
}

void SpiMaster::init()
{
    // Start in safe unpowered state until the sensor driver explicitly powers the rail.
    set_bus_powered(false);
}

void SpiMaster::set_bus_powered(bool powered)
{
    if (!powered) {
        if (powered_) {
            uint32_t guard = 100000U;
            while ((reg_->SR & SPI_SR_BSY) != 0U && guard-- > 0U) {
            }
            reg_->CR1 &= ~SPI_CR1_SPE;
        }
        // Drive CS/SCK low and float MISO so the unpowered transducer is never back-powered
        // through its ESD protection diodes while TPS22945 (SENS_ON) is off.
        gpio::output(cs_, false, false, gpio::Pull::none, gpio::Speed::low);
        gpio::output(sck_, false, false, gpio::Pull::none, gpio::Speed::low);
        gpio::input(miso_, gpio::Pull::none);
        powered_ = false;
        return;
    }

    // Deselect CS (high) before handing SCK/MISO back to SPI3 AF6.
    gpio::output(cs_, true, false, gpio::Pull::none, gpio::Speed::medium);
    gpio::alternate(sck_, gpio::Pull::none, gpio::Speed::medium);
    gpio::alternate(miso_, gpio::Pull::none, gpio::Speed::medium);
    configure_peripheral();
    last_done_cycles_ = DWT->CYCCNT;
    powered_ = true;
}

bool SpiMaster::transfer(const uint8_t* tx, uint8_t* rx, size_t n)
{
    if (!powered_ || n == 0U) return false;

    if (min_gap_us_ > 0U) {
        const uint32_t need = min_gap_us_ * (SystemCoreClock / 1000000U);
        while (DWT->CYCCNT - last_done_cycles_ < need) {
        }
    }

    auto* dr8 = reinterpret_cast<volatile uint8_t*>(&reg_->DR);
    // Drain any stale RX FIFO bytes before asserting CS.
    uint32_t flush_guard = 16U;
    while ((reg_->SR & SPI_SR_RXNE) != 0U && flush_guard-- > 0U) {
        (void)*dr8;
    }

    gpio::write(cs_, false);
    if (cs_setup_us_ > 0U) {
        platform::delay_us(cs_setup_us_);
    }

    bool ok = true;
    for (size_t i = 0; i < n; i++) {
        uint32_t guard = 200000U;
        while ((reg_->SR & SPI_SR_TXE) == 0U) {
            if (--guard == 0U) {
                ok = false;
                break;
            }
        }
        if (!ok) break;
        *dr8 = (tx != nullptr) ? tx[i] : 0x00U;

        guard = 200000U;
        while ((reg_->SR & SPI_SR_RXNE) == 0U) {
            if (--guard == 0U) {
                ok = false;
                break;
            }
        }
        if (!ok) break;
        const uint8_t byte = *dr8;
        if (rx != nullptr) rx[i] = byte;
    }

    uint32_t bsy_guard = 200000U;
    while ((reg_->SR & SPI_SR_BSY) != 0U && bsy_guard-- > 0U) {
    }
    if (bsy_guard == 0U) ok = false;

    gpio::write(cs_, true);
    last_done_cycles_ = DWT->CYCCNT;
    return ok;
}

}  // namespace airspeed::stm32f3
