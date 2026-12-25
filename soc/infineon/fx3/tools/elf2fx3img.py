#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
# SPDX-License-Identifier: Apache-2.0

"""Convert an ARM ELF file into an FX3 boot image (.img).

Format: Infineon AN76405 (001-76405 Rev. *L), section 4.4, Table 14:

    'C' 'Y' bImageCTL bImageType           header (bImageType 0xB0: normal image)
    dLength dAddress dData[dLength]        one record per section, lengths in 32-bit words
    0       dProgramEntry                  termination record
    dCheckSum                              32-bit sum of all dData words

Each loadable ELF segment (PT_LOAD with file contents) becomes one section,
placed at its physical (load) address and padded to a multiple of 4 bytes.
Uninitialized data (.bss) is not part of the image; the firmware zeroes it.

Usage: elf2fx3img.py input.elf output.img
"""

import struct
import sys

PT_LOAD = 1
EM_ARM = 40
IMAGE_TYPE_NORMAL = 0xB0
# bImageCTL: bit 0 = 0: executable (jump to the program entry when done).
# Bits 3:1 and 5:4 only matter for I2C EEPROM boot (AN76405 Table 19):
# 6 = "64 KB (128K ATMEL and 256K ST Electronics)", 01 = 400 kHz. That suits the
# CYUSB3KIT-003's 256 KB ST M24M02 and is also what the SDK's elf2img writes.
IMAGE_CTL = 0x1C


def load_segments(elf):
    if elf[:4] != b"\x7fELF":
        raise ValueError("not an ELF file")
    if elf[4] != 1 or elf[5] != 1:
        raise ValueError("expected a 32-bit little-endian ELF file")
    (_, e_machine, _, e_entry, e_phoff, _, _, _, e_phentsize, e_phnum) = struct.unpack_from(
        "<HHIIIIIHHH", elf, 16
    )
    if e_machine != EM_ARM:
        raise ValueError(f"not an ARM ELF file (e_machine {e_machine})")

    segments = []
    for i in range(e_phnum):
        (p_type, p_offset, _, p_paddr, p_filesz, _, _, _) = struct.unpack_from(
            "<IIIIIIII", elf, e_phoff + i * e_phentsize
        )
        if p_type != PT_LOAD or p_filesz == 0:
            continue
        if p_paddr % 4 != 0:
            raise ValueError(f"segment at 0x{p_paddr:08x} is not 32-bit aligned")
        data = elf[p_offset : p_offset + p_filesz]
        data += b"\0" * (-len(data) % 4)
        segments.append((p_paddr, data))
    if not segments:
        raise ValueError("no loadable segments")
    return e_entry, segments


def build_image(entry, segments):
    out = bytearray(b"CY" + bytes([IMAGE_CTL, IMAGE_TYPE_NORMAL]))
    checksum = 0
    for address, data in segments:
        words = struct.unpack(f"<{len(data) // 4}I", data)
        out += struct.pack("<II", len(words), address)
        out += data
        checksum = (checksum + sum(words)) & 0xFFFFFFFF
    out += struct.pack("<II", 0, entry)
    out += struct.pack("<I", checksum)
    return bytes(out), checksum


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__.strip().splitlines()[-1])
    with open(sys.argv[1], "rb") as f:
        entry, segments = load_segments(f.read())
    image, checksum = build_image(entry, segments)
    with open(sys.argv[2], "wb") as f:
        f.write(image)
    for address, data in segments:
        print(f"section 0x{address:08x}  {len(data):6d} bytes")
    print(f"entry   0x{entry:08x}")
    print(f"checksum 0x{checksum:08x}, image {len(image)} bytes")


if __name__ == "__main__":
    main()
