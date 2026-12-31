# SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
# SPDX-License-Identifier: Apache-2.0
# Infineon EZ-USB FX20

zephyr_include_directories(.)
zephyr_sources(soc.c m0p_start.S)

# The Cortex-M0+ boots first: its code goes at the start of flash.
zephyr_linker_sources(ROM_START SORT_KEY 0x0m0p m0p_start.ld)

set(SOC_LINKER_SCRIPT ${ZEPHYR_BASE}/include/zephyr/arch/arm/cortex_m/scripts/linker.ld CACHE INTERNAL "")
