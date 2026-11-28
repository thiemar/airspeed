#!/usr/bin/env python3
"""Combine µBL bootloader and stamped application into a single flash image at 0x08000000."""

import argparse
import pathlib
import sys


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--bootloader", required=True)
    ap.add_argument("--app", required=True)
    ap.add_argument("--app-offset", required=True, type=lambda s: int(s, 0))
    ap.add_argument("--output", required=True)
    args = ap.parse_args()

    bl = pathlib.Path(args.bootloader).read_bytes()
    app = pathlib.Path(args.app).read_bytes()
    if len(bl) > args.app_offset:
        print(f"ERROR: bootloader ({len(bl)} B) exceeds app offset ({args.app_offset} B)",
              file=sys.stderr)
        return 1

    pad = b"\xff" * (args.app_offset - len(bl))
    out = pathlib.Path(args.output)
    out.write_bytes(bl + pad + app)
    return 0


if __name__ == "__main__":
    sys.exit(main())
