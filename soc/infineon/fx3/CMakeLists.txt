# SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
# SPDX-License-Identifier: Apache-2.0
# Infineon (Cypress) EZ-USB FX3

zephyr_include_directories(.)
zephyr_sources(irq_vic.c)
zephyr_sources_ifdef(CONFIG_REBOOT reboot.c)
if(CONFIG_PM OR CONFIG_POWEROFF)
  zephyr_sources(power.c)
endif()
zephyr_sources_ifdef(CONFIG_SOC_INFINEON_FX3_DMA fx3_dma.c)
zephyr_sources_ifdef(CONFIG_SOC_INFINEON_FX3_GPIO_IRQ fx3_gpio_irq.c)

# Zephyr has no ARMv5 linker script yet; the Cortex-A/R one works for the ARM926EJ-S.
set(SOC_LINKER_SCRIPT ${ZEPHYR_BASE}/include/zephyr/arch/arm/cortex_a_r/scripts/linker.ld CACHE INTERNAL "")

# Boot image (AN76405 4.4) for the ROM bootloader's USB, I2C and SPI boot:
# zephyr.img next to zephyr.elf, loaded by the "fx3" west runner.
set_property(GLOBAL APPEND PROPERTY extra_post_build_commands
  COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/tools/elf2fx3img.py
          ${KERNEL_ELF_NAME} ${KERNEL_NAME}.img
)
set_property(GLOBAL APPEND PROPERTY extra_post_build_byproducts
  ${PROJECT_BINARY_DIR}/${KERNEL_NAME}.img
)
