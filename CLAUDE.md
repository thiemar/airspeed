<!-- Auto-synced from AGENTS.md via `mucore.py sync-agents`. Edit AGENTS.md instead. -->

# AGENTS.md — thiemar/airspeed

`thiemar/airspeed` is the DroneCAN airspeed sensor firmware for the Thiemar SPD001 rev 2
(`com.thiemar.p7000d-v1`, STM32F302K8 + MS4525DO SPI pressure transducer), built on
[µcore](third_party/mucore/README.md).

## Shared Platform Rules & Skills

Shared firmware invariants, bring-up procedures, and skills are mirrored from
`third_party/mucore/agents/` into `.agents/` and `.claude/`. After bumping
`third_party/mucore`, re-sync with:

```bash
python3 third_party/mucore/tools/mucore.py sync-agents --target .
```

## Build & Verify Commands

```bash
# Host unit & DroneCAN peer-bus tests (ASan + UBSan)
cmake --preset host && cmake --build --preset host && ctest --preset host

# Production STM32F302K8 firmware + µBL bootloader + combined SWD image
cmake --preset spd001-r2 && cmake --build --preset spd001-r2

# Standalone SWD build (no bootloader)
cmake --preset spd001-r2-swd && cmake --build --preset spd001-r2-swd

# Formatting and static analysis (clang-format 18 + clang-tidy 18)
git ls-files 'src/*.h' 'src/*.hpp' 'src/*.c' 'src/*.cpp' 'boards/*.h' 'boards/*.hpp' 'boards/*.c' 'boards/*.cpp' 'tests/*.h' 'tests/*.hpp' 'tests/*.c' 'tests/*.cpp' \
  | grep -v '^src/dronecan/dronecan\.[ch]$' | xargs clang-format-18 --dry-run -Werror
cmake --preset host -B build-tidy -DCMAKE_C_COMPILER=clang-18 -DCMAKE_CXX_COMPILER=clang++-18 -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
run-clang-tidy-18 -p build-tidy -quiet "$PWD/(src/(core|drivers)|tests)/"
```

## Board-Specific Notes

- **PA8 / CAN_RX tap**: `PA8` is tied to `CAN_RX` on the PCB and must remain a floating input.
- **No back-powering U4**: Keep `PB7` (`SENS_ON`) low and `SPI3` pins parked low while the
  MS4525DO load switch (`TPS22945`) is disabled.
- **Zero-cal safety**: Safe cold-boot auto-zero (`auto_zero=1`) skips zeroing after any
  abnormal reset or repeated unconfirmed µBL boot so cruise dynamic pressure is never zeroed.
