#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Convert an RP2350 Arm ELF to a UF2 file for drag-and-drop onto the Pico 2's RP2350 drive.

usage: elf2uf2.py firmware.elf out.uf2

Writes every loadable segment that lands in flash (by load address), in 256-byte UF2 blocks with the
RP2350 Arm secure family ID.  Standard library only.
"""
import struct
import sys

FAMILY_RP2350_ARM_S = 0xE48BFF59
FLASH_LO, FLASH_HI = 0x10000000, 0x14000000
MAGIC0, MAGIC1, MAGIC_END = 0x0A324655, 0x9E5D5157, 0x0AB16F30
FLAG_FAMILY = 0x00002000
PAYLOAD = 256


def flash_image(elf):
    if elf[:4] != b"\x7fELF" or elf[4] != 1 or elf[5] != 1:
        sys.exit("not a 32-bit little-endian ELF")
    phoff, = struct.unpack_from("<I", elf, 28)
    phentsize, phnum = struct.unpack_from("<HH", elf, 42)
    mem = {}
    for i in range(phnum):
        p_type, p_offset, _vaddr, p_paddr, p_filesz, _memsz, _flags, _align = struct.unpack_from(
            "<8I", elf, phoff + i * phentsize)
        if p_type != 1 or p_filesz == 0:          # PT_LOAD with bytes in the file
            continue
        if not (FLASH_LO <= p_paddr and p_paddr + p_filesz <= FLASH_HI):
            sys.exit("segment at 0x%08x is not in flash" % p_paddr)
        data = elf[p_offset:p_offset + p_filesz]
        for j, b in enumerate(data):
            mem[p_paddr + j] = b
    return mem


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    mem = flash_image(open(sys.argv[1], "rb").read())
    if not mem:
        sys.exit("nothing to write")
    pages = sorted({a & ~(PAYLOAD - 1) for a in mem})
    out = bytearray()
    for n, page in enumerate(pages):
        data = bytes(mem.get(page + i, 0) for i in range(PAYLOAD))
        hdr = struct.pack("<8I", MAGIC0, MAGIC1, FLAG_FAMILY, page, PAYLOAD, n, len(pages),
                          FAMILY_RP2350_ARM_S)
        block = hdr + data + bytes(476 - PAYLOAD) + struct.pack("<I", MAGIC_END)
        assert len(block) == 512
        out += block
    open(sys.argv[2], "wb").write(out)
    print("%s: %d blocks, 0x%08x..0x%08x" % (sys.argv[2], len(pages), pages[0], pages[-1] + PAYLOAD))


if __name__ == "__main__":
    main()
