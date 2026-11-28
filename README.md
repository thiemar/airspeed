# thiemar/airspeed

MIT-licensed, bare-metal DroneCAN airspeed sensor firmware for the **Thiemar SPD001 rev 2**
(`com.thiemar.p7000d-v1`) differential pressure airspeed board, built on the no-RTOS NVIC
rate-group architecture established by `sfwa/airlink` and `thiemar/mucan`, using
[µBL](https://github.com/thiemar/mubl) as the bootloader and
[sfwa/dronecan](https://github.com/sfwa/dronecan) for the DroneCAN protocol stack.

## Hardware (`SPD001_r2`)

Derived from `UAV Schematics/airspeed` (`Airspeed.pdf`, `MCU.SchDoc`, `CAN.SchDoc`, `airspeed.csv`):

| Subsystem | Part | MCU Pins | Notes |
| --- | --- | --- | --- |
| MCU | STM32F302K8U6 (UFQFPN-32) | — | 72 MHz Cortex-M4F, 64 KiB Flash (32 × 2 KiB pages), 16 KiB SRAM |
| Clock | `Y1` 8 MHz 3.3 V active XO (`535-9558-1-ND`) | `PF0/OSC_IN` (`PF1` NC) | Driven in **HSE bypass** mode (`RCC_CR_HSEBYP`), PLL ×9 = 72 MHz; 64 MHz HSI fallback |
| CAN | `U2` NXP TJA1051T/3 | `PA11` (`CAN_RX` AF9), `PA12` (`CAN_TX` AF9), `PB6` (`CAN_SILENT` active-HIGH) | `PA8/TIM1_CH1` is wired to `CAN_RX` on the PCB and is kept as a floating input |
| Sensor Power | `U3` TI TPS22945DCKR (100 mA load switch) | `PB7` (`SENS_ON` active-HIGH) | Feeds `U4` via 2.2 µF EMIFIL `B1` + `C12`; used for automatic fault power-cycle recovery |
| Pressure Sensor | `U4` MS4525DO (`SPI3`) | `PB3` (`SCK` AF6), `PB4` (`MISO` AF6), `PA15` (`NSS`/CS GPIO) | Mode 0, 562.5 kHz (`PCLK1/64`), 4-byte pressure + 11-bit temperature read |
| Debug | `P1` 10-pin Cortex SWD header | `PA13` (`SWDIO`), `PA14` (`SWCLK`), `NRST` | Standard 1.27 mm SWD |

> **BOM note:** `MCU.SchDoc` and `airspeed.csv` list `4525DO-DS5AI001DP` (the 5 V I²C ordering
> code), while the PCB powers `U4` from 3.3 V (`U3` fed from `3V3`) and routes pins 3–5 to `SPI3`
> (`PB4`/`PB3`/`PA15`, which have no hardware I²C on STM32F302K8). The matching 3.3 V SPI ±1 PSI
> (±6894.757 Pa) part is `4525DO-DS3AS001DP`. Boards populated with an alternate range such as a
> ±100 mbar Honeywell HSC (`±10000 Pa`) or Type B (5–95%) transducer can be configured at runtime
> via `press_range_pa` and `sensor_type`.

## Flash & RAM Layout

Defined once in `boards/spd001-r2/mubl/board.h` and shared by µBL and the application linker script:

| Region | Address | Size | Purpose |
| --- | --- | ---: | --- |
| µBL Bootloader | `0x08000000 – 0x080027FF` | 10 KiB | DroneCAN-only µBL (`MUBL_BOARD_ID=3025`, `MUBL_DC_WAIT_ALLOC=1`, `MUBL_MAX_BOOT_ATTEMPTS=3`) |
| Application | `0x08002800 – 0x0800EFFF` | 50 KiB | `airspeed` firmware with stamped µBL/ArduPilot `AppDescriptor` |
| Persistent Config | `0x0800F000 – 0x0800FFFF` | 4 KiB | CRC-32 ping-pong parameter storage (2 × 2 KiB pages, preserved across updates) |
| µBL Handoff RAM | `0x20000000 – 0x200000FF` | 256 B | Retained-RAM handoff block (bitrate, node ID, boot-loop count, OTA path) |
| Application RAM | `0x20000100 – 0x20003FFF` | 15.75 KiB | `.data`, `.bss`, `.noinit` fault capture, and stack |

## Architecture

```
boards/spd001-r2/      Board definition, pin map, OpenOCD config, and µBL board.h
boards/host/           Host simulation target for ASan/UBSan unit tests
src/hal/               Hardware-agnostic interfaces (SpiDevice, CanBus, GpioOut, FlashStorage)
src/drivers/           Portable MS4525DO / Honeywell HSC SPI driver with power-cycle recovery
src/dronecan/          Generated sfwa/dronecan classic-CAN library (regenerate via tools/gen_dronecan.sh)
src/core/              Single-precision Saint-Venant airspeed math, Butterworth LPF, safe zero-cal,
                       ping-pong flash config, DroneCAN airspeed node, NVIC scheduler
src/arch/cortex_m/     Cortex-M4F startup, RAM vector table, .noinit fault capture, NVIC backend
src/chip/stm32f3/      Direct CMSIS register drivers (72 MHz HSE bypass, TIM2/TIM6, SPI3, bxCAN, Flash, IWDG)
src/mubl/              µBL application descriptor & retained-RAM handoff (plus SWD stub)
src/app/               Rate groups: 500 Hz sensor, 200 Hz (+ RX-woken) DroneCAN, 10 Hz watchdog/confirm
tests/                 Host unit tests and full DroneCAN peer-bus integration tests
```

## DroneCAN Interface

- **Identity:** `com.thiemar.p7000d-v1`, HW v1.0, 12-byte STM32 UID zero-padded to 16 bytes, stamped SW version / VCS hash / image CRC.
- **Published messages:**
  - `uavcan.equipment.air_data.RawAirData` (default 20 Hz, `pubp_raw`): filtered differential pressure, sensor temperature (`differential_pressure_sensor_temperature` & `static_air_temperature` for ArduPilot `AP_Airspeed_DroneCAN`), and estimated variance.
  - `uavcan.equipment.air_data.IndicatedAirspeed` (default 20 Hz, `pubp_ias`): compressible ISA airspeed and propagated variance.
  - `uavcan.equipment.air_data.TrueAirspeed` (default 20 Hz, `pubp_tas`): compressible TAS using subscribed `StaticPressure` / `StaticTemperature` (5 s freshness timeout; falls back to sensor temperature or ISA) with propagated variance.
  - `uavcan.protocol.NodeStatus` (1 Hz) with 16-bit `vendor_specific_status_code`: bits 0–3 sensor power-cycle count, bits 4–5 zero-cal state, bit 6 sensor healthy, bit 7 external pressure active, bit 8 external temperature active, bit 9 CAN error warning, bit 10 HSE fallback, bit 11 previous fault captured.
- **Subscribed messages:** `StaticPressure`, `StaticTemperature`.
- **Node ID allocation:** Handled exclusively by µBL (`MUBL_DC_WAIT_ALLOC=1`): the bootloader autobauds and waits until a dynamic node ID is allocated before starting the boot countdown and handing the allocated node ID and CAN bitrate to the application. The application does not perform dynamic node ID allocation and resets back into µBL if started without a valid node ID.
- **Services:** `GetNodeInfo`, `param.GetSet`, `param.ExecuteOpcode` (`SAVE`/`ERASE`), `RestartNode`, `file.BeginFirmwareUpdate` (passes server node ID and image path through µBL handoff).

### Parameters

| Parameter | Type | Default | Range | Description |
| --- | --- | ---: | --- | --- |
| `can_node_id` | int | `0` | `0..127` | `0` = use µBL bootloader-allocated node ID; `1..127` = static override |
| `can_bitrate` | int | `0` | `0`, `125k`–`1M` | `0` = use µBL handoff bitrate (or silent autobaud on SWD) |
| `pubp_raw` | int (µs) | `50000` | `0..1000000` | `RawAirData` period (`0` disables) |
| `pubp_tas` | int (µs) | `50000` | `0..1000000` | `TrueAirspeed` period (`0` disables) |
| `pubp_ias` | int (µs) | `50000` | `0..1000000` | `IndicatedAirspeed` period (`0` disables) |
| `lpf_cutoff_hz` | real (Hz) | `10.0` | `0.0..200.0` | 2nd-order Butterworth LPF cutoff on `dP` (`0` bypasses) |
| `press_range_pa` | real (Pa) | `6894.757` | `100..100000` | Symmetric full-scale `±Pa` (`6894.757` = 1 PSI MS4525DO, `10000` = 100 mbar HSC) |
| `press_offset_pa` | real (Pa) | `0.0` | `-1000..1000` | Persistent differential pressure zero offset |
| `press_scale` | real | `1.0` | `0.5..2.0` | Installation / pitot scale factor on `dP` |
| `sensor_type` | int | `0` | `0..1` | `0` = Type A (10–90%), `1` = Type B (5–95%) |
| `auto_zero` | int | `1` | `0..2` | `0` = off, `1` = safe cold-boot auto-zero, `2` = unconditional bench auto-zero |
| `use_sens_temp` | int | `1` | `0..1` | Fall back to sensor temperature for TAS when CAN `StaticTemperature` is absent |

## Key Fixes & Improvements Over Legacy Firmware

1. **Active XO clock (`HSEBYP`):** Original `stm32f30xxx_rcc.c` cleared `RCC_CR_HSEBYP` even though `Y1` is an active CMOS oscillator driving `PF0` with `PF1` open. Both µBL and the application now configure `HSEBYP = 1` with a clean 64 MHz HSI fallback.
2. **Uninitialized `ias_lpf_coeff` bug:** Original `main.cpp` accidentally wrote `tas_lpf_coeff` inside the `ias_interval` branch, leaving `ias_lpf_coeff` uninitialized stack garbage and clobbering the TAS filter coefficient.
3. **Sensor pressure scaling mismatch:** Original `pressure_from_count()` hardcoded ±100 mbar (±10,000 Pa, Honeywell HSC) instead of the board's ±1 PSI (±6894.757 Pa) MS4525DO range (~45% pressure / ~20% airspeed error). Now defaults to ±6894.757 Pa and is runtime-configurable.
4. **Linear pressure filtering & 4-byte temperature readout:** Filters differential pressure linearly at a deterministic 500 Hz rate with a 2nd-order Butterworth LPF before `sqrt` (eliminating zero-airspeed rectification bias), reads the full 4-byte SPI frame to extract 11-bit sensor temperature, and publishes `RawAirData` for ArduPilot compatibility.
5. **Exact single-precision Saint-Venant math & variance propagation:** Replaces `fast_powf()` (which suffered severe cancellation near `q/P = 0`) with a cancellation-free range-reduced binomial series exact to float32 precision, validates external `StaticPressure`/`StaticTemperature` bounds and staleness, and propagates real pressure/atmosphere variances.
6. **Hardware fault recovery & safety:** Proper SPI3 8-bit `SSM|SSI` framing with bounded timeouts, DWT-timed CS setup/hold, non-back-powering pin parking, automatic `TPS22945` (`PB7`) sensor power-cycle recovery on diagnostic faults/timeouts, safe cold-boot auto-zero (never zeroes out cruise pressure after a watchdog/in-flight reboot), 4 s `IWDG`, `.noinit` fault capture, targeted bxCAN hardware acceptance filters, and µBL boot confirmation + OTA handoff.

## Building & Testing

```bash
# Host unit + DroneCAN peer-bus integration tests (AddressSanitizer + UBSan)
cmake --preset host
cmake --build --preset host
ctest --preset host

# Production firmware + µBL bootloader + stamped .bin, .apj, and factory combined image
cmake --preset spd001-r2
cmake --build --preset spd001-r2

# Direct SWD image at 0x08000000 (no bootloader; uses listen-only CAN autobaud)
cmake --preset spd001-r2-swd
cmake --build --preset spd001-r2-swd
```

Outputs in `build/spd001-r2/`:
- `mubl.bin` / `mubl.hex` — µBL DroneCAN bootloader (`<= 10 KiB`)
- `airspeed.bin` — descriptor-stamped application image for DroneCAN OTA
- `airspeed.apj` — ArduPilot/Mission Planner package
- `airspeed-combined.bin` — `mubl.bin` + stamped `airspeed.bin` for single-shot SWD flashing at `0x08000000`

### Regenerating DroneCAN Sources

```bash
./tools/gen_dronecan.sh
```

## License

MIT License. See [LICENSE](LICENSE).
