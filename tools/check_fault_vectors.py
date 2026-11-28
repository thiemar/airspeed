#!/usr/bin/env python3
"""Verify Cortex-M fault vectors capture faults/reset and never spin in an infinite loop."""

import argparse
import re
import subprocess
import sys

EXPECTED_FAULTS = {
    3: "hard_fault_entry",
    4: "mem_manage_entry",
    5: "bus_fault_entry",
    6: "usage_fault_entry",
}


def symbols(nm: str, elf: str):
    out = subprocess.check_output([nm, "-n", "-S", elf], text=True)
    by_name, by_addr, sizes = {}, {}, {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 4:
            addr = int(parts[0], 16)
            by_name[parts[3]] = addr
            sizes[parts[3]] = int(parts[1], 16)
            by_addr.setdefault(addr, parts[3])
        elif len(parts) == 3:
            addr = int(parts[0], 16)
            by_name[parts[2]] = addr
            by_addr.setdefault(addr, parts[2])
    return by_name, by_addr, sizes


def vector_table(objdump: str, elf: str, start: int, size: int) -> list[int]:
    out = subprocess.check_output(
        [objdump, "-s", "-j", ".isr_vector",
         f"--start-address=0x{start:x}", f"--stop-address=0x{start + size:x}", elf],
        text=True,
    )
    data = bytearray()
    for line in out.splitlines():
        m = re.match(r"^\s*[0-9a-f]+((?: [0-9a-f]{2,8}){1,4})  ", line)
        if m:
            for word in m.group(1).split():
                data += bytes.fromhex(word)
    return [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data) - 3, 4)]


def self_loops(objdump: str, elf: str) -> set[int]:
    out = subprocess.check_output([objdump, "-d", elf], text=True)
    loops: set[int] = set()
    for line in out.splitlines():
        m = re.match(r"^\s*([0-9a-f]+):\s+(?:[0-9a-f]{4}\s+){1,2}\s*b(?:\.n|\.w)?\s+([0-9a-f]+)\b", line)
        if m and int(m.group(1), 16) == int(m.group(2), 16):
            loops.add(int(m.group(1), 16))
    return loops


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--objdump", default="arm-none-eabi-objdump")
    ap.add_argument("--nm", default="arm-none-eabi-nm")
    ap.add_argument("elf")
    args = ap.parse_args()

    by_name, by_addr, sizes = symbols(args.nm, args.elf)
    if "vector_table" not in by_name:
        print(f"ERROR: vector_table not found in {args.elf}", file=sys.stderr)
        return 1

    vectors = vector_table(args.objdump, args.elf, by_name["vector_table"], sizes["vector_table"])
    loops = self_loops(args.objdump, args.elf)
    if len(vectors) < 16:
        print(f"ERROR: .isr_vector has only {len(vectors)} entries", file=sys.stderr)
        return 1

    errors: list[str] = []
    for idx, entry in enumerate(vectors[2:], start=2):
        if entry == 0:
            continue
        target = entry & ~1
        name = by_addr.get(target, f"0x{target:08x}")
        if idx in EXPECTED_FAULTS:
            expected_addr = by_name.get(EXPECTED_FAULTS[idx])
            if expected_addr is None or target != expected_addr:
                errors.append(f"vector {idx} -> {name}, expected {EXPECTED_FAULTS[idx]}")
        if target in loops:
            errors.append(f"vector {idx} -> {name}, which spins in a self-loop")

    if errors:
        print(f"ERROR: fault/exception vector checks failed in {args.elf}:", file=sys.stderr)
        for e in errors:
            print("  " + e, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
