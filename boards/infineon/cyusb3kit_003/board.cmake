# SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
# SPDX-License-Identifier: Apache-2.0

# USB boot through the FX3 ROM bootloader (jumper J4 in).
board_set_flasher_ifnset(fx3)
board_finalize_runner_args(fx3)

# JTAG through the kit's USB-serial chip (micro-USB J8); west debug loads the
# ELF into RAM over JTAG. No SRST is wired, so nothing is reset.
board_runner_args(openocd "--cmd-reset-halt=halt")
include(${ZEPHYR_BASE}/boards/common/openocd.board.cmake)
