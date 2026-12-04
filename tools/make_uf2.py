#!/usr/bin/env python3
"""Wrap a flat RP2350 flash image (.bin) into a UF2 file for drag-and-drop flashing.

Usage: make_uf2.py input.bin output.uf2 [base_address_hex]

Picotool is not required, so the firmware can be built with only a cross
compiler, CMake and Ninja.
"""
import struct
import sys

UF2_MAGIC_START0 = 0x0A324655  # "UF2\n"
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END = 0x0AB16F30
FLAG_FAMILY_ID = 0x00002000
RP2350_ARM_S_FAMILY_ID = 0xE48BFF59
FLASH_BASE = 0x10000000
PAYLOAD = 256
BLOCK = 512


def main() -> int:
    if len(sys.argv) not in (3, 4):
        print(__doc__)
        return 2
    base = int(sys.argv[3], 16) if len(sys.argv) == 4 else FLASH_BASE
    with open(sys.argv[1], "rb") as f:
        data = f.read()
    data += b"\xff" * (-len(data) % PAYLOAD)
    n_blocks = len(data) // PAYLOAD
    with open(sys.argv[2], "wb") as out:
        for i in range(n_blocks):
            hdr = struct.pack(
                "<8I", UF2_MAGIC_START0, UF2_MAGIC_START1, FLAG_FAMILY_ID,
                base + i * PAYLOAD, PAYLOAD, i, n_blocks, RP2350_ARM_S_FAMILY_ID,
            )
            out.write(hdr + data[i * PAYLOAD:(i + 1) * PAYLOAD] + b"\x00" * (BLOCK - 32 - PAYLOAD - 4)
                      + struct.pack("<I", UF2_MAGIC_END))
    print(f"{sys.argv[2]}: {n_blocks} blocks, {len(data)} bytes")
    return 0


if __name__ == "__main__":
    sys.exit(main())
