.. zephyr:board:: kit_fx20_fmc_001

Overview
********

The EZ-USB FX20 Development Kit (KIT_FX20_FMC_001) carries a CYUSB4024 EZ-USB
FX20: an Arm Cortex-M4F at 150 MHz beside a Cortex-M0+, 512 KB of flash, 128 KB
of SRAM, 1 MB of buffer RAM, a USB 3.2 Gen 2x2 (20 Gbit/s) device port and two
LVDS/LVCMOS ports for image sensors or FPGAs (datasheet 002-33684). Zephyr runs
on the Cortex-M4; the Cortex-M0+ starts it and serves the chip's system calls,
such as the ones that program the flash.

Hardware
********

- USB Type-C connector J2: the SuperSpeedPlus device port, which also powers the
  kit.
- USB Type-C connector J3: the chip's full-speed USB port, meant for logging.
- 24 MHz crystal.
- Two 256 Mbit S25FS256S QSPI flashes.
- User LED1 on P11.5 (active low), user button SW2 on P13.0 (PMODE, active high)
  and reset button SW3.
- SWD header J6 (1 VTref, 2 GND, 3 reset, 4 SWCLK, 5 SWDIO).
- 2x20 header J5 with the low speed signals: UART, I2C, I2S, PDM, CAN FD and
  GPIO. Pins 1 and 2 are the 5 V and 3.3 V supplies.
- FMC HPC connectors: J8 to mount the kit on an FPGA board, and J7, which passes
  the signals of J8 that the kit leaves unused on to another FMC board.
- Jumpers J9, J10, J12 and J13 set the I/O voltage: pins 1-2 for 1.8 V, pins 2-3
  for 3.3 V. J9 is the supply of the low speed signals and SWD, J10 that of the
  port control signals, J12 and J13 those of port 0 and port 1. LVDS needs J12
  and J13 at 3.3 V.

The storage partition, for settings, is the top 512 KB of the ``qspi_flash0``
flash: the internal flash writes in rows of 512 bytes, too large for it.

Supported Features
==================

.. zephyr:board-supported-hw::

USB
===

J2 is ``zephyr_udc0``. It runs at High Speed unless the application enables
:kconfig:option:`CONFIG_USBD_MAX_SPEED_SUPER` and has a SuperSpeed
configuration; the driver then asks for SuperSpeedPlus Gen 2x2, and the link
trains to what the host and cable do. The ``maximum-speed`` property limits the
speed. Transfers from and to buffers in the ``HBW_SRAM`` memory region, aligned
to 16 bytes, are not copied, which the full throughput needs:

.. code-block:: c

   static uint8_t buf[N] __aligned(16)
   Z_GENERIC_SECTION(LINKER_DT_NODE_REGION_NAME(DT_NODELABEL(hbw_app_sram)));

Remote wakeup works at Full and High Speed, not at SuperSpeed.

USB stops in Deep Sleep: call :c:func:`usbd_disable` before forcing
suspend-to-idle and :c:func:`usbd_enable` after it. If the port is left on
instead, it comes back at High Speed.

USB audio in both directions with a packet every 125 us works at High Speed with
:kconfig:option:`CONFIG_SPEED_OPTIMIZATIONS`. It does not work yet at
SuperSpeed: the processor falls behind and the host stops playback.

Sensor Interface
================

The two LVDS/LVCMOS ports have a driver of their own, declared in
:file:`include/zephyr/drivers/misc/infineon_fx20_sip/infineon_fx20_sip.h`.
Zephyr's video API has no driver for them yet.

Programming and Debugging
*************************

.. zephyr:board-supported-runners::

Console
=======

The console is SEGGER RTT on the SWD connection. The
``kit-fx20-j3-console`` snippet moves it to a USB serial port on J3:

.. zephyr-app-commands::
   :zephyr-app: samples/hello_world
   :board: kit_fx20_fmc_001
   :snippets: kit-fx20-j3-console
   :goals: build

Flashing
========

The kit has no debugger of its own: connect a J-Link, with J-Link software
V7.62 or later, to J6. J-Link does not know the chip by itself. Infineon ships
the device definition as ``JLinkDevices.zip`` with its FX20 code examples, for
example `mtb-example-fx20-slave-fifo-5bit`_. Unpack its ``JLinkDevices`` folder
to the place `SEGGER's Device Support Kit page`_ names for your system, such as
``~/Library/Application Support/SEGGER/JLinkDevices`` on macOS or
``~/.config/SEGGER/JLinkDevices`` on Linux.

Writing the internal flash replaces the kit's factory USB bootloader.

.. zephyr-app-commands::
   :zephyr-app: samples/hello_world
   :board: kit_fx20_fmc_001
   :goals: flash

Debugging
=========

.. zephyr-app-commands::
   :zephyr-app: samples/hello_world
   :board: kit_fx20_fmc_001
   :goals: debug

.. _mtb-example-fx20-slave-fifo-5bit: https://github.com/Infineon/mtb-example-fx20-slave-fifo-5bit
.. _SEGGER's Device Support Kit page: https://kb.segger.com/J-Link_Device_Support_Kit
