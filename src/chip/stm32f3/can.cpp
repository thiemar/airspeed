// STM32F302 bxCAN interrupt-driven driver (DroneCAN 29-bit extended frames).
// - FIFO 0 receives subscribed broadcast air data (StaticPressure, StaticTemperature).
// - FIFO 1 receives DroneCAN service requests addressed to this node.
// - 3 TX mailboxes in chronological request order (TXFP) preserve multi-frame transfer ordering.
// - Controls TJA1051T/3 silent-mode pin (PB6 on SPD001_r2).
#include "arch/cortex_m/irq.hpp"
#include "chip/stm32f3/peripherals.hpp"
#include "dronecan.h"
#include "hal/platform.hpp"

#include <cstring>

namespace airspeed::stm32f3 {

namespace {

BxCan* g_can = nullptr;

void can_rx0_isr() { if (g_can) g_can->on_rx_irq(0); }
void can_rx1_isr() { if (g_can) g_can->on_rx_irq(1); }
void can_tx_isr()  { if (g_can) g_can->on_tx_irq(); }

struct BitTiming {
    uint16_t brp;
    uint8_t ts1;
    uint8_t ts2;
};

// Largest time quanta per bit in [8..20] dividing pclk exactly, sample point closest to 87.5%.
bool compute_timing(uint32_t pclk, uint32_t bitrate, BitTiming& out)
{
    if (bitrate == 0U) return false;
    for (uint32_t tq = 20U; tq >= 8U; tq--) {
        const uint32_t per = bitrate * tq;
        if (pclk % per != 0U) continue;
        const uint32_t brp = pclk / per;
        if (brp == 0U || brp > 1024U) continue;
        uint32_t ts1 = (tq * 7U + 4U) / 8U - 1U;
        if (ts1 > 16U) ts1 = 16U;
        const uint32_t ts2 = tq - 1U - ts1;
        if (ts2 < 1U || ts2 > 8U) continue;
        out.brp = static_cast<uint16_t>(brp);
        out.ts1 = static_cast<uint8_t>(ts1);
        out.ts2 = static_cast<uint8_t>(ts2);
        return true;
    }
    return false;
}

bool wait_flag(volatile uint32_t& reg, uint32_t mask, uint32_t expect)
{
    uint32_t limit = 500000U;
    while ((reg & mask) != expect) {
        if (limit-- == 0U) return false;
    }
    return true;
}

}  // namespace

BxCan::BxCan(Pin rx, Pin tx, Pin silent_pin, bool silent_active_high)
    : rx_pin_(rx), tx_pin_(tx), silent_pin_(silent_pin), silent_active_high_(silent_active_high)
{}

void BxCan::set_filter_bank(uint8_t bank, uint8_t fifo, uint32_t id, uint32_t mask)
{
    const uint32_t bit = 1U << bank;
    CAN->FMR |= CAN_FMR_FINIT;
    CAN->FA1R &= ~bit;
    CAN->FS1R |= bit;   // 32-bit scale
    CAN->FM1R &= ~bit;  // mask mode
    if (fifo != 0U) CAN->FFA1R |= bit;
    else CAN->FFA1R &= ~bit;
    CAN->sFilterRegister[bank].FR1 = ((id & 0x1FFFFFFFU) << CAN_RI0R_EXID_Pos) | CAN_RI0R_IDE;
    CAN->sFilterRegister[bank].FR2 = ((mask & 0x1FFFFFFFU) << CAN_RI0R_EXID_Pos) | CAN_RI0R_IDE | CAN_RI0R_RTR;
    CAN->FA1R |= bit;
    CAN->FMR &= ~CAN_FMR_FINIT;
}

bool BxCan::init(uint32_t bitrate, bool listen_only)
{
    g_can = this;
    listen_only_ = listen_only;
    rx_ring_.clear();

    // Put transceiver in silent mode while reconfiguring CAN peripheral.
    gpio::output(silent_pin_, silent_active_high_, false, gpio::Pull::none, gpio::Speed::low);
    gpio::alternate(rx_pin_, gpio::Pull::up, gpio::Speed::high);
    gpio::alternate(tx_pin_, gpio::Pull::none, gpio::Speed::high);

    RCC->APB1ENR |= RCC_APB1ENR_CANEN;
    (void)RCC->APB1ENR;
    RCC->APB1RSTR |= RCC_APB1RSTR_CANRST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_CANRST;

    BitTiming t{};
    if (!compute_timing(clock::pclk1_hz(), bitrate, t)) {
        return false;
    }
    bitrate_ = bitrate;

    // Leave sleep mode and enter initialization mode.
    CAN->MCR = CAN_MCR_INRQ;
    if (!wait_flag(CAN->MSR, CAN_MSR_INAK, CAN_MSR_INAK)) return false;

    // TXFP: transmit mailboxes in FIFO request order (required for DroneCAN multi-frame).
    // ABOM: automatic bus-off recovery.
    CAN->MCR = CAN_MCR_INRQ | CAN_MCR_TXFP | CAN_MCR_ABOM;
    CAN->BTR = (listen_only ? CAN_BTR_SILM : 0U) |
               ((static_cast<uint32_t>(t.ts2 - 1U)) << CAN_BTR_TS2_Pos) |
               ((static_cast<uint32_t>(t.ts1 - 1U)) << CAN_BTR_TS1_Pos) |
               (static_cast<uint32_t>(t.brp - 1U));

    // Disable all filter banks, then install initial acceptance filters.
    CAN->FMR |= CAN_FMR_FINIT;
    CAN->FA1R = 0U;
    CAN->FMR &= ~CAN_FMR_FINIT;

    if (listen_only) {
        // Accept any 29-bit extended data frame for autobaud detection.
        set_filter_bank(0, 0, 0U, 0U);
    } else {
        set_node_filter(0U);
    }

    // Leave initialization mode (waits for 11 recessive bits).
    CAN->MCR &= ~CAN_MCR_INRQ;
    if (!wait_flag(CAN->MSR, CAN_MSR_INAK, 0U)) return false;

    // Release transceiver from silent mode when entering normal operation.
    if (!listen_only) {
        gpio::write(silent_pin_, !silent_active_high_);
    }

    // Reset last error code to "no change" (7) so bus-error polling starts clean.
    (void)take_bus_error();

    CAN->IER = CAN_IER_FMPIE0 | CAN_IER_FMPIE1 | CAN_IER_TMEIE;
    irq::attach(USB_LP_CAN_RX0_IRQn, can_rx0_isr, irq::prio_can_isr);
    irq::attach(CAN_RX1_IRQn, can_rx1_isr, irq::prio_can_isr);
    irq::attach(USB_HP_CAN_TX_IRQn, can_tx_isr, irq::prio_can_isr);
    return true;
}

void BxCan::set_node_filter(uint8_t node_id)
{
    if (listen_only_) return;

    // Bank 0: DroneCAN service requests addressed to node_id routed to FIFO 1.
    // Dynamic node ID allocation is handled exclusively by µBL, so bank 0 stays disabled if node_id == 0.
    if (node_id == 0U) {
        CAN->FMR |= CAN_FMR_FINIT;
        CAN->FA1R &= ~1U;
        CAN->FMR &= ~CAN_FMR_FINIT;
    } else {
        const uint32_t svc_req_id = 0x8000U | (static_cast<uint32_t>(node_id & 0x7FU) << 8) | 0x80U;
        set_filter_bank(0, 1, svc_req_id, 0x0000FF80U);
    }

    // Bank 1 & 2: subscribed air-data broadcasts routed to FIFO 0.
    set_filter_bank(1, 0,
                    static_cast<uint32_t>(UAVCAN_EQUIPMENT_AIR_DATA_STATICPRESSURE_ID) << 8,
                    0x00FFFF80U);
    set_filter_bank(2, 0,
                    static_cast<uint32_t>(UAVCAN_EQUIPMENT_AIR_DATA_STATICTEMPERATURE_ID) << 8,
                    0x00FFFF80U);
}

bool BxCan::receive(hal::CanFrame& out)
{
    return rx_ring_.pop(out);
}

bool BxCan::transmit(uint32_t id, const uint8_t* data, uint8_t len)
{
    if (listen_only_) return false;
    const uint32_t tsr = CAN->TSR;
    if ((tsr & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)) == 0U) {
        return false;
    }
    const uint32_t mb = (tsr & CAN_TSR_CODE_Msk) >> CAN_TSR_CODE_Pos;
    if (mb > 2U) return false;

    uint32_t lo = 0;
    uint32_t hi = 0;
    const uint8_t n = len > 8U ? 8U : len;
    if (n > 0U && data != nullptr) {
        uint8_t buf[8]{};
        std::memcpy(buf, data, n);
        std::memcpy(&lo, buf, 4);
        std::memcpy(&hi, buf + 4, 4);
    }

    CAN->sTxMailBox[mb].TDTR = n;
    CAN->sTxMailBox[mb].TDLR = lo;
    CAN->sTxMailBox[mb].TDHR = hi;
    CAN->sTxMailBox[mb].TIR = ((id & 0x1FFFFFFFU) << CAN_TI0R_EXID_Pos) | CAN_TI0R_IDE | CAN_TI0R_TXRQ;
    return true;
}

bool BxCan::tx_idle() const
{
    constexpr uint32_t all_empty = CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2;
    return (CAN->TSR & all_empty) == all_empty;
}

bool BxCan::take_bus_error()
{
    const uint32_t lec = (CAN->ESR & CAN_ESR_LEC_Msk) >> CAN_ESR_LEC_Pos;
    CAN->ESR = CAN_ESR_LEC_Msk;  // write 0b111 so any subsequent bus error updates LEC
    return lec != 0U && lec != 7U;
}

bool BxCan::error_warning() const
{
    return (CAN->ESR & (CAN_ESR_EWGF | CAN_ESR_EPVF | CAN_ESR_BOFF)) != 0U;
}

void BxCan::on_rx_irq(uint8_t fifo)
{
    volatile uint32_t& rfr = (fifo == 0U) ? CAN->RF0R : CAN->RF1R;
    const uint32_t fmp_mask = (fifo == 0U) ? CAN_RF0R_FMP0 : CAN_RF1R_FMP1;
    const uint32_t rfom_bit = (fifo == 0U) ? CAN_RF0R_RFOM0 : CAN_RF1R_RFOM1;
    const uint32_t fovr_bit = (fifo == 0U) ? CAN_RF0R_FOVR0 : CAN_RF1R_FOVR1;

    bool got_frame = false;
    while ((rfr & fmp_mask) != 0U) {
        const uint64_t now = platform::time_us();
        const uint32_t rir = CAN->sFIFOMailBox[fifo].RIR;
        const uint32_t rdtr = CAN->sFIFOMailBox[fifo].RDTR;
        const uint32_t lo = CAN->sFIFOMailBox[fifo].RDLR;
        const uint32_t hi = CAN->sFIFOMailBox[fifo].RDHR;
        rfr = rfom_bit;
        uint32_t wait = 64U;
        while ((rfr & rfom_bit) != 0U && wait-- > 0U) {}

        if ((rir & CAN_RI0R_IDE) != 0U && (rir & CAN_RI0R_RTR) == 0U) {
            hal::CanFrame f{};
            // RIxR packs STID[10:0] (bits 31:21) and EXID[17:0] (bits 20:3) contiguously at >> 3.
            f.id = rir >> CAN_RI0R_EXID_Pos;
            const uint8_t dlc = static_cast<uint8_t>(rdtr & CAN_RDT0R_DLC_Msk);
            f.len = dlc > 8U ? 8U : dlc;
            f.ts_us = now;
            std::memcpy(f.data, &lo, 4);
            std::memcpy(f.data + 4, &hi, 4);
            if (!rx_ring_.push(f)) {
                rx_dropped_.fetch_add(1, std::memory_order_relaxed);
            } else {
                got_frame = true;
            }
        }
    }

    if ((rfr & fovr_bit) != 0U) {
        rfr = fovr_bit;
        rx_dropped_.fetch_add(1, std::memory_order_relaxed);
    }

    if (got_frame && rx_wakeup_ != nullptr) {
        rx_wakeup_();
    }
}

void BxCan::on_tx_irq()
{
    const uint32_t clear_bits = CAN->TSR & (CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2);
    if (clear_bits != 0U) {
        CAN->TSR = clear_bits;
        if (rx_wakeup_ != nullptr) {
            rx_wakeup_();
        }
    }
}

}  // namespace airspeed::stm32f3
