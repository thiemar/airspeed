// STM32F302 GPIO register driver.
#include "chip/stm32f3/peripherals.hpp"

namespace airspeed::stm32f3::gpio {

void enable_port(GPIO_TypeDef* port)
{
    uint32_t bit = 0;
    if (port == GPIOA) bit = RCC_AHBENR_GPIOAEN;
    else if (port == GPIOB) bit = RCC_AHBENR_GPIOBEN;
    else if (port == GPIOC) bit = RCC_AHBENR_GPIOCEN;
    else if (port == GPIOD) bit = RCC_AHBENR_GPIODEN;
    else if (port == GPIOF) bit = RCC_AHBENR_GPIOFEN;
    if (bit != 0U) {
        RCC->AHBENR |= bit;
        (void)RCC->AHBENR;
    }
}

void output(Pin p, bool initial_high, bool open_drain, Pull pull, Speed speed)
{
    enable_port(p.port);
    write(p, initial_high);

    const uint32_t shift2 = static_cast<uint32_t>(p.num) * 2U;
    const uint32_t bit = 1U << p.num;

    if (open_drain) p.port->OTYPER |= bit;
    else p.port->OTYPER &= ~bit;

    p.port->OSPEEDR = (p.port->OSPEEDR & ~(3U << shift2)) | (static_cast<uint32_t>(speed) << shift2);
    p.port->PUPDR   = (p.port->PUPDR   & ~(3U << shift2)) | (static_cast<uint32_t>(pull)  << shift2);
    p.port->MODER   = (p.port->MODER   & ~(3U << shift2)) | (1U << shift2);
}

void input(Pin p, Pull pull)
{
    enable_port(p.port);
    const uint32_t shift2 = static_cast<uint32_t>(p.num) * 2U;
    p.port->PUPDR = (p.port->PUPDR & ~(3U << shift2)) | (static_cast<uint32_t>(pull) << shift2);
    p.port->MODER = (p.port->MODER & ~(3U << shift2));
}

void alternate(Pin p, Pull pull, Speed speed, bool open_drain)
{
    enable_port(p.port);
    const uint32_t shift2 = static_cast<uint32_t>(p.num) * 2U;
    const uint32_t bit = 1U << p.num;

    if (open_drain) p.port->OTYPER |= bit;
    else p.port->OTYPER &= ~bit;

    const uint32_t afr_idx = p.num >> 3;
    const uint32_t afr_shift = (p.num & 7U) * 4U;
    p.port->AFR[afr_idx] = (p.port->AFR[afr_idx] & ~(0xFU << afr_shift)) |
                           (static_cast<uint32_t>(p.af & 0xFU) << afr_shift);
    p.port->OSPEEDR = (p.port->OSPEEDR & ~(3U << shift2)) | (static_cast<uint32_t>(speed) << shift2);
    p.port->PUPDR   = (p.port->PUPDR   & ~(3U << shift2)) | (static_cast<uint32_t>(pull)  << shift2);
    p.port->MODER   = (p.port->MODER   & ~(3U << shift2)) | (2U << shift2);
}

void write(Pin p, bool high)
{
    p.port->BSRR = high ? (1U << p.num) : (1U << (p.num + 16U));
}

bool read(Pin p)
{
    return (p.port->IDR & (1U << p.num)) != 0U;
}

}  // namespace airspeed::stm32f3::gpio

namespace airspeed::stm32f3 {

GpioOutput::GpioOutput(Pin pin, bool initial_high, bool open_drain,
                       gpio::Pull pull, gpio::Speed speed)
    : pin_(pin), initial_(initial_high), open_drain_(open_drain), pull_(pull), speed_(speed)
{}

void GpioOutput::init() { gpio::output(pin_, initial_, open_drain_, pull_, speed_); }
void GpioOutput::write(bool high) { gpio::write(pin_, high); }

}  // namespace airspeed::stm32f3
