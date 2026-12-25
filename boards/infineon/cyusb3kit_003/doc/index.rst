.. zephyr:board:: cyusb3kit_003

Overview
********

The EZ-USB FX3 SuperSpeed Explorer Kit (CYUSB3KIT-003) carries a CYUSB3014
EZ-USB FX3: an ARM926EJ-S (ARMv5TEJ) at up to 200 MHz with 512 KB of system RAM,
16 KB of instruction TCM and 8 KB of data TCM, a USB 3.0 device controller and the
GPIF II parallel interface.

Hardware
********

- 19.2 MHz crystal; no 32 kHz input, so the system timer runs on the backup
  clock derived from the crystal.
- USB-serial bridge (CY7C65215) on micro-USB J8: the FX3 UART on GPIO55 (TX) and
  GPIO56 (RX), and the FX3 JTAG pins.
- User LED2 on GPIO54 (active low), user button SW2 on GPIO45 (active low).
- Jumper J4 (PMODE) in: the FX3 boots its ROM USB bootloader (04B4:00F3).

Supported Features
==================

.. zephyr:board-supported-hw::

The MMU is on with the FX3's fixed flat translation table, and both caches are
on.

USB
===

The FX3's USB connector is a USB device port. It runs at High Speed by default.
For SuperSpeed, set ``maximum-speed = "super-speed"`` on ``zephyr_udc0``, enable
:kconfig:option:`CONFIG_USBD_MAX_SPEED_SUPER` and give the application a
SuperSpeed configuration. The kit does not support the FX3's USB host and OTG
function (kit user guide 3.6).

Programming and Debugging
*************************

.. zephyr:board-supported-runners::

The firmware runs from system RAM, starting at 0x40003000; the first 12 KB hold
the hardware's DMA descriptors. Each build also writes :file:`zephyr.img`, a
boot image for the FX3 ROM bootloader (Infineon AN76405).

Flashing
========

With jumper J4 in, the FX3 boots its USB bootloader. ``west flash`` loads
:file:`zephyr.img` into RAM through it and starts it; it needs pyusb. Nothing is
written to the boot EEPROM, so the application is gone after a reset.

.. zephyr-app-commands::
   :zephyr-app: samples/hello_world
   :board: cyusb3kit_003
   :goals: flash

Debugging
=========

The USB-serial bridge on J8 also drives the FX3 JTAG pins, and OpenOCD uses it
as an OpenJTAG adapter. ``west debug`` loads the ELF into RAM over JTAG. No
reset line is wired: reset the board with its RESET button.

.. zephyr-app-commands::
   :zephyr-app: samples/hello_world
   :board: cyusb3kit_003
   :goals: debug
