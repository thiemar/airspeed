#!/usr/bin/env python3
"""Verify ARM ELF startup/memory boundaries and µBL stamped application descriptor."""

import argparse
import pathlib
import struct
import subprocess
import sys
import zlib

AP_DESC_MAGIC = bytes([0x40, 0xA2, 0xE4, 0xF1, 0x64, 0x68, 0x91, 0x06])


def load_symbols(nm: str, elf: str) -> dict[str, int]:
    out = subprocess.check_output([nm, "-n", elf], text=True)
    syms: dict[str, int] = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 3:
            try:
                syms[parts[-1]] = int(parts[0], 16)
            except ValueError:
                pass
    return syms


def check_elf_boundaries(nm: str, elf: str, flash_origin: int, flash_end: int,
                         ram_origin: int, ram_end: int, min_stack: int) -> list[str]:
    errs: list[str] = []
    s = load_symbols(nm, elf)
    required = ["_sidata", "_sdata", "_edata", "_sbss", "_ebss", "_estack", "Reset_Handler"]
    for name in required:
        if name not in s:
            errs.append(f"missing symbol {name}")
    if errs:
        return errs

    for name in ("_sidata", "_sdata", "_edata", "_sbss", "_ebss"):
        if s[name] % 4 != 0:
            errs.append(f"{name}=0x{s[name]:08x} is not 4-byte aligned")

    if not (flash_origin <= s["Reset_Handler"] < flash_end):
        errs.append(f"Reset_Handler=0x{s['Reset_Handler']:08x} outside FLASH [0x{flash_origin:08x}, 0x{flash_end:08x})")
    if not (ram_origin <= s["_sdata"] <= s["_edata"] <= s["_sbss"] <= s["_ebss"] <= s["_estack"] == ram_end):
        errs.append(
            f"RAM layout invalid: sdata=0x{s['_sdata']:08x} edata=0x{s['_edata']:08x} "
            f"sbss=0x{s['_sbss']:08x} ebss=0x{s['_ebss']:08x} estack=0x{s['_estack']:08x} "
            f"(expected RAM [0x{ram_origin:08x}, 0x{ram_end:08x}])"
        )
    if s["_estack"] - s["_ebss"] < min_stack:
        errs.append(f"free stack {s['_estack'] - s['_ebss']} B < min_stack {min_stack} B")
    return errs


def check_stamped_bin(bin_path: str, flash_origin: int, flash_end: int,
                      ram_origin: int, ram_end: int, expected_board_id: int) -> list[str]:
    errs: list[str] = []
    data = pathlib.Path(bin_path).read_bytes()
    if len(data) < 64:
        return [f"binary too small ({len(data)} B)"]
    sp, reset = struct.unpack_from("<II", data, 0)
    if not (ram_origin < sp <= ram_end) or (sp & 7) != 0:
        errs.append(f"initial SP=0x{sp:08x} invalid")
    if not (flash_origin <= reset < flash_origin + len(data)) or (reset & 1) == 0:
        errs.append(f"reset vector=0x{reset:08x} not Thumb inside image")

    off = data.find(AP_DESC_MAGIC, 8)
    if off < 0 or (off & 3) != 0:
        errs.append("µBL/AP descriptor magic not found on word boundary")
        return errs
    crc1, crc2, img_size, _git, _maj, _min, board_id = struct.unpack_from("<IIIIBBH", data, off + 8)
    if img_size != len(data):
        errs.append(f"descriptor image_size={img_size} != file size {len(data)}")
    if board_id != expected_board_id:
        errs.append(f"descriptor board_id={board_id} != expected {expected_board_id}")
    # ArduPilot/µBL crc32_small: reflected 0xEDB88320, no initial or final inversion.
    want_crc1 = (~zlib.crc32(data[:off + 8], 0xFFFFFFFF)) & 0xFFFFFFFF
    want_crc2 = (~zlib.crc32(data[off + 24:], 0xFFFFFFFF)) & 0xFFFFFFFF
    if crc1 != want_crc1 or crc2 != want_crc2:
        errs.append(f"descriptor CRC mismatch: got ({crc1:#010x},{crc2:#010x}), want ({want_crc1:#010x},{want_crc2:#010x})")
    return errs


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--nm", default="arm-none-eabi-nm")
    ap.add_argument("--elf", required=True)
    ap.add_argument("--bin")
    ap.add_argument("--flash-origin", required=True, type=lambda s: int(s, 0))
    ap.add_argument("--flash-size", required=True, type=lambda s: int(s, 0))
    ap.add_argument("--ram-origin", required=True, type=lambda s: int(s, 0))
    ap.add_argument("--ram-size", required=True, type=lambda s: int(s, 0))
    ap.add_argument("--min-stack", default=2048, type=int)
    ap.add_argument("--board-id", type=int)
    args = ap.parse_args()

    errs = check_elf_boundaries(args.nm, args.elf,
                                args.flash_origin, args.flash_origin + args.flash_size,
                                args.ram_origin, args.ram_origin + args.ram_size,
                                args.min_stack)
    if args.bin and args.board_id is not None:
        errs += check_stamped_bin(args.bin,
                                  args.flash_origin, args.flash_origin + args.flash_size,
                                  args.ram_origin, args.ram_origin + args.ram_size,
                                  args.board_id)
    if errs:
        for e in errs:
            print(f"ERROR: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
