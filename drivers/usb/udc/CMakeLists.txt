# Copyright (c) 2021 Nordic Semiconductor ASA
# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources(udc_common.c)
zephyr_library_include_directories(${ZEPHYR_BASE}/drivers/usb/common/)

zephyr_library_sources_ifdef(CONFIG_UDC_DWC2 udc_dwc2.c)
zephyr_library_sources_ifdef(CONFIG_UDC_NRF udc_nrf.c)
zephyr_library_sources_ifdef(CONFIG_UDC_KINETIS udc_kinetis.c)
zephyr_library_sources_ifdef(CONFIG_UDC_SKELETON udc_skeleton.c)
zephyr_library_sources_ifdef(CONFIG_UDC_VIRTUAL udc_virtual.c)
zephyr_library_sources_ifdef(CONFIG_UDC_SMARTBOND udc_smartbond.c)
zephyr_library_sources_ifdef(CONFIG_UDC_STM32 udc_stm32.c)
zephyr_library_sources_ifdef(CONFIG_UDC_IT51XXX udc_it51xxx.c)
zephyr_library_sources_ifdef(CONFIG_UDC_IT82XX2 udc_it82xx2.c)
zephyr_library_sources_ifdef(CONFIG_UDC_MCHP_UDPHS_G1 udc_mchp_udphs_g1.c)
zephyr_library_sources_ifdef(CONFIG_UDC_NXP_EHCI udc_mcux_ehci.c)
zephyr_library_sources_ifdef(CONFIG_UDC_NXP_IP3511 udc_mcux_ip3511.c)
zephyr_library_sources_ifdef(CONFIG_UDC_NUMAKER udc_numaker.c)
zephyr_library_sources_ifdef(CONFIG_UDC_RPI_PICO udc_rpi_pico.c)
zephyr_library_sources_ifdef(CONFIG_UDC_AMBIQ udc_ambiq.c)
zephyr_library_sources_ifdef(CONFIG_UDC_RENESAS_RA udc_renesas_ra.c)
zephyr_library_sources_ifdef(CONFIG_UDC_MAX32 udc_max32.c)
zephyr_library_sources_ifdef(CONFIG_UDC_SAM0 udc_sam0.c)
zephyr_library_sources_ifdef(CONFIG_UDC_SAM_UDP udc_sam_udp.c)
zephyr_library_sources_ifdef(CONFIG_UDC_SAM_USBC udc_sam_usbc.c)
zephyr_library_sources_ifdef(CONFIG_UDC_SAM_USBHS udc_sam_usbhs.c)
zephyr_library_sources_ifdef(CONFIG_UDC_BFLB_V1 udc_bflb_v1.c)
zephyr_library_sources_ifdef(CONFIG_UDC_INFINEON_FX3 udc_infineon_fx3.c)
zephyr_library_sources_ifdef(CONFIG_UDC_INFINEON_USBFS udc_infineon_usbfs.c)
if(CONFIG_UDC_INFINEON_FX20)
  # Infineon's USBFXStack, fetched by west: it ships no Zephyr build files
  set(usbfxstack_dir ${ZEPHYR_HAL_INFINEON_MODULE_DIR}/../usbfxstack/sources)
  if(NOT EXISTS ${usbfxstack_dir})
    message(FATAL_ERROR "USBFXStack is missing: run 'west update usbfxstack'")
  endif()
  zephyr_library_include_directories(
    ${usbfxstack_dir}/fx_usb_common
    ${usbfxstack_dir}/fx_utils
    ${usbfxstack_dir}/hb_dma
  )
  zephyr_library_sources(
    udc_infineon_fx20.c
    ${usbfxstack_dir}/fx_usb_common/cy_usbhs_cal_drv.c
    ${usbfxstack_dir}/fx_utils/cy_usbhs_dw_wrapper.c
  )
  zephyr_library_sources_ifdef(CONFIG_UDC_INFINEON_FX20_SUPERSPEED
    udc_infineon_fx20_ss.c
    ${usbfxstack_dir}/fx_usb_common/cy_usbss_cal_drv.c
    ${usbfxstack_dir}/hb_dma/cy_hbdma.c
  )
endif()
