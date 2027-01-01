# SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
# SPDX-License-Identifier: Apache-2.0

# Infineon's USBFXStack, fetched by west: it ships no Zephyr build files
set(usbfxstack_dir ${ZEPHYR_HAL_INFINEON_MODULE_DIR}/../usbfxstack/sources)
if(NOT EXISTS ${usbfxstack_dir})
  message(FATAL_ERROR "USBFXStack is missing: run 'west update usbfxstack'")
endif()

# The driver's header uses the library's
zephyr_include_directories(
  ${usbfxstack_dir}/lvds_lvcmos
  ${usbfxstack_dir}/hb_dma
  ${usbfxstack_dir}/fx_usb_common
  ${usbfxstack_dir}/fx_utils
)

zephyr_library()
zephyr_library_sources(
  infineon_fx20_sip.c
  no_custom_training.c
  ${usbfxstack_dir}/lvds_lvcmos/cy_lvds.c
)
