# SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
# SPDX-License-Identifier: Apache-2.0
# Infineon EZ-USB FX20

# The pins are those of PSoC 6, so its pinctrl_soc.h serves
zephyr_include_directories(. ../cat1a/common ../common/include)
# Infineon's Zephyr drivers tell the chip families apart by this
zephyr_compile_definitions(COMPONENT_CAT1A)
zephyr_sources(soc.c m0p_start.S)
zephyr_sources_ifdef(CONFIG_PM power.c)

# The Cortex-M0+ boots first: its code goes at the start of flash.
zephyr_linker_sources(ROM_START SORT_KEY 0x0m0p m0p_start.ld)
# The library's functions that have to run from RAM, such as Deep Sleep entry
zephyr_linker_sources(RAMFUNC_SECTION SORT_KEY 0 ../cat1a/common/ram_func.ld)

# Infineon's driver for the DMA of the buffer RAM, from its USBFXStack
if(CONFIG_INFINEON_FX20_HBDMA)
  set(hbdma_dir ${ZEPHYR_HAL_INFINEON_MODULE_DIR}/../usbfxstack/sources)
  zephyr_library_named(infineon_fx20_hbdma)
  zephyr_library_include_directories(
    ${hbdma_dir}/fx_usb_common
    ${hbdma_dir}/fx_utils
    ${hbdma_dir}/hb_dma
  )
  zephyr_library_sources(${hbdma_dir}/hb_dma/cy_hbdma.c)
endif()

set(SOC_LINKER_SCRIPT ${ZEPHYR_BASE}/include/zephyr/arch/arm/cortex_m/scripts/linker.ld CACHE INTERNAL "")
