# SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
# SPDX-License-Identifier: Apache-2.0

# J-Link needs Infineon's device description for the CYUSB4024.
board_runner_args(jlink "--device=USBFX_512_128_CM4" "--speed=1000")
include(${ZEPHYR_BASE}/boards/common/jlink.board.cmake)
