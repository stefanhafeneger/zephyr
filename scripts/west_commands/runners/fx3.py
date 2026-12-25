# SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
# SPDX-License-Identifier: Apache-2.0

'''Runner for the Infineon EZ-USB FX3 ROM bootloader (USB boot).

Loads a boot image (zephyr.img, written by the FX3 SoC's post-build step)
into RAM over USB and starts it. Protocol: Infineon AN76405
(001-76405 Rev. *L), sections 4.2.10-4.2.11 and 4.4:

- write: bmRequestType 0x40, bRequest 0xA0, wValue/wIndex = address
  low/high half, up to 4 KB of data
- read:  bmRequestType 0xC0, same fields (used to verify every chunk)
- jump:  bmRequestType 0x40, wValue/wIndex = program entry, no data

The bootloader enumerates as 04B4:00F3 when the chip boots from USB
(PMODE; on the CYUSB3KIT-003, jumper J4 in) and nothing else was loaded.
'''

import os
import struct
import time

from runners.core import RunnerCaps, ZephyrBinaryRunner

try:
    import usb.core
    import usb.util

    MISSING_REQUIREMENTS = False
except ImportError:
    MISSING_REQUIREMENTS = True

FX3_VID = 0x04B4
FX3_BOOTLOADER_PID = 0x00F3
VENDOR_OUT = 0x40
VENDOR_IN = 0xC0
REQ_RAM = 0xA0
CHUNK = 4096  # "4K max" per vendor write (AN76405 4.2.11)
IMAGE_TYPE_NORMAL = 0xB0


def parse_image(img):
    '''Return (sections, entry) of an FX3 boot image; check its checksum.'''
    if len(img) < 4 or img[:2] != b'CY':
        raise RuntimeError('not an FX3 boot image (no "CY" header)')
    if img[3] != IMAGE_TYPE_NORMAL:
        raise RuntimeError(f'unsupported FX3 image type 0x{img[3]:02x}')
    pos, checksum, sections = 4, 0, []
    while True:
        if len(img) < pos + 8:
            raise RuntimeError('FX3 image truncated')
        words, address = struct.unpack_from('<II', img, pos)
        pos += 8
        if words == 0:
            entry = address
            break
        data = img[pos : pos + 4 * words]
        if len(data) != 4 * words:
            raise RuntimeError('FX3 image truncated')
        checksum = (checksum + sum(struct.unpack(f'<{words}I', data))) & 0xFFFFFFFF
        sections.append((address, data))
        pos += 4 * words
    if len(img) < pos + 4 or struct.unpack_from('<I', img, pos)[0] != checksum:
        raise RuntimeError('FX3 image checksum mismatch')
    return sections, entry


class Fx3BinaryRunner(ZephyrBinaryRunner):
    '''Runner front-end for the FX3 ROM bootloader over USB.'''

    def __init__(self, cfg, img, timeout):
        super().__init__(cfg)
        self.img = img
        self.timeout = timeout

    @classmethod
    def name(cls):
        return 'fx3'

    @classmethod
    def capabilities(cls):
        return RunnerCaps(commands={'flash'})

    @classmethod
    def do_add_parser(cls, parser):
        parser.add_argument('--img', help='FX3 boot image; default: zephyr.img next to zephyr.elf')
        parser.add_argument(
            '--timeout',
            type=float,
            default=10.0,
            help='seconds to wait for the bootloader (04B4:00F3) to appear; default 10',
        )

    @classmethod
    def do_create(cls, cfg, args):
        img = args.img
        if img is None and cfg.elf_file is not None:
            img = os.path.splitext(cfg.elf_file)[0] + '.img'
        return Fx3BinaryRunner(cfg, img, args.timeout)

    def find_bootloader(self):
        dev = usb.core.find(idVendor=FX3_VID, idProduct=FX3_BOOTLOADER_PID)
        if dev is None and self.timeout > 0:
            self.logger.info(
                'waiting for the FX3 bootloader (04B4:00F3); reset the board with USB boot selected'
            )
            end = time.monotonic() + self.timeout
            while dev is None and time.monotonic() < end:
                time.sleep(0.2)
                dev = usb.core.find(idVendor=FX3_VID, idProduct=FX3_BOOTLOADER_PID)
        if dev is None:
            raise RuntimeError(
                'FX3 bootloader (04B4:00F3) not found; reset the board with '
                'USB boot selected (CYUSB3KIT-003: jumper J4 in)'
            )
        return dev

    def do_run(self, command, **kwargs):
        if MISSING_REQUIREMENTS:
            raise RuntimeError("pyusb not found; install with 'pip install pyusb'")
        if self.img is None or not os.path.isfile(self.img):
            raise RuntimeError(f'FX3 boot image not found: {self.img}')

        with open(self.img, 'rb') as f:
            sections, entry = parse_image(f.read())
        dev = self.find_bootloader()

        rev = dev.ctrl_transfer(VENDOR_IN, REQ_RAM, 0x0020, 0xFFFF, 4)
        self.logger.debug('bootloader revision %s', bytes(rev).hex(' '))

        for address, data in sections:
            self.logger.info(f'writing {len(data)} bytes at 0x{address:08x}')
            for off in range(0, len(data), CHUNK):
                chunk = data[off : off + CHUNK]
                a = address + off
                dev.ctrl_transfer(VENDOR_OUT, REQ_RAM, a & 0xFFFF, a >> 16, chunk)
                back = dev.ctrl_transfer(VENDOR_IN, REQ_RAM, a & 0xFFFF, a >> 16, len(chunk))
                if bytes(back) != chunk:
                    raise RuntimeError(f'FX3 read-back mismatch at 0x{a:08x}')

        self.logger.info(f'starting at 0x{entry:08x}')
        try:
            dev.ctrl_transfer(VENDOR_OUT, REQ_RAM, entry & 0xFFFF, entry >> 16, None)
        except usb.core.USBError as e:
            # The bootloader may leave the bus before the status stage completes.
            self.logger.debug('jump request: %s', e)
        usb.util.dispose_resources(dev)
