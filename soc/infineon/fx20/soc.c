/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/sys/__assert.h>

#include <cy_device.h>
#include <cy_sysclk.h>
#include <cy_syslib.h>
#include <cy_wdt.h>

#define FLL_PATH 0U /* clock path 0 goes through the FLL */
#define PLL_PATH 1U /* clock path 1 goes through PLL0 */
#define PLL_HZ   CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC

#define USB_PLL_PATH  2U /* clock path 2 goes through PLL1 */
#define USB_CLK_HF    2U /* the root clock of the full-speed USB block */
#define USB_RESET_DIV 2U /* 16-bit peripheral clock divider number */
#define ECO_HZ        24000000U

/* IMO (8 MHz) -> PLL0 -> CLK_HF0, the tree of Infineon's KIT_FX20_FMC_001 setup */
static void clock_init(void)
{
	static const cy_stc_pll_config_t pll = {
		.inputFreq = CY_SYSCLK_IMO_FREQ,
		.outputFreq = PLL_HZ,
		.lfMode = false,
		.outputMode = CY_SYSCLK_FLLPLL_OUTPUT_AUTO,
	};
	cy_en_sysclk_status_t status;

	/* Raise the wait states and set the dividers before the clock goes up. */
	Cy_SysLib_SetWaitStates(false, PLL_HZ / MHZ(1));
	Cy_SysClk_ClkFastSetDivider(0U); /* Cortex-M4: CLK_HF0 / 1 */
	Cy_SysClk_ClkPeriSetDivider(1U); /* peripherals: CLK_HF0 / 2 */
	Cy_SysClk_ClkSlowSetDivider(0U); /* Cortex-M0+: CLK_PERI / 1 */

	status = Cy_SysClk_ClkPathSetSource(PLL_PATH, CY_SYSCLK_CLKPATH_IN_IMO);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_PllConfigure(PLL_PATH, &pll);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_PllEnable(PLL_PATH, 10000U);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);

	status = Cy_SysClk_ClkHfSetDivider(0U, CY_SYSCLK_CLKHF_NO_DIVIDE);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_ClkHfSetSource(0U, CY_SYSCLK_CLKHF_IN_CLKPATH1);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);

	ARG_UNUSED(status);
}

/* The 24 MHz crystal: USB's reference for the Hi-Speed PHY, and the audio clock's */
#define NEEDS_ECO (DT_HAS_COMPAT_STATUS_OKAY(infineon_fx20_udc) || NEEDS_AUDIO_CLOCK)
#define NEEDS_AUDIO_CLOCK                                                                          \
	(DT_HAS_COMPAT_STATUS_OKAY(infineon_pdm) || DT_HAS_COMPAT_STATUS_OKAY(infineon_i2s))

#if NEEDS_ECO
/* The values of Infineon's kit setup */
static void eco_init(void)
{
	cy_en_sysclk_status_t status;

	status = Cy_SysClk_EcoConfigure(ECO_HZ, 18U /* pF */, 50U /* ohm */, 100U /* uW */);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_EcoEnable(3000U);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);

	ARG_UNUSED(status);
}
#endif

#if DT_HAS_COMPAT_STATUS_OKAY(infineon_fx20_udc)
/*
 * Turn on the block that holds the SuperSpeed controller and the buffer RAM.
 * Its DMA starts from CLK_HF4; the USB driver raises that clock when a link is
 * up.
 */
static void usbss_init(void)
{
	cy_en_sysclk_status_t status;

	status = Cy_SysClk_ClkHfSetSource(4U, CY_SYSCLK_CLKHF_IN_CLKPATH1);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_ClkHfSetDivider(4U, CY_SYSCLK_CLKHF_NO_DIVIDE);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_ClkHfEnable(4U);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	ARG_UNUSED(status);

	/* One stall cycle between the CPU's accesses to the buffer RAM */
	MAIN_REG->CTRL = MAIN_REG_CTRL_IP_ENABLED_Msk |
			 (1UL << MAIN_REG_CTRL_NUM_FAST_AHB_STALL_CYCLES_Pos) |
			 MAIN_REG_CTRL_STALL_FAST_AHB_WRITE_Msk |
			 (1UL << MAIN_REG_CTRL_NUM_SLOW_AHB_STALL_CYCLES_Pos) |
			 MAIN_REG_CTRL_STALL_SLOW_AHB_WRITE_Msk |
			 (3UL << MAIN_REG_CTRL_DMA_SRC_SEL_Pos); /* CLK_HF4 */
}
#endif

#if DT_HAS_COMPAT_STATUS_OKAY(infineon_smif)
/* The serial memory interface: CLK_HF1, PLL0 / 2 = 75 MHz */
static void smif_clock_init(void)
{
	cy_en_sysclk_status_t status;

	status = Cy_SysClk_ClkHfSetSource(1U, CY_SYSCLK_CLKHF_IN_CLKPATH1);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_ClkHfSetDivider(1U, CY_SYSCLK_CLKHF_DIVIDE_BY_2);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_ClkHfEnable(1U);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);

	ARG_UNUSED(status);
}
#endif

#if NEEDS_AUDIO_CLOCK
/*
 * The interface clock of PDM and TDM is CLK_HF3: 49.152 MHz (1024 x 48 kHz).
 * The FLL makes twice that from the crystal (its output has to be at least 2.2
 * times its input). Sample rates of the 48 kHz family come out exact; those of
 * the 44.1 kHz family only to a few per cent.
 */
static void audio_clock_init(void)
{
	cy_en_sysclk_status_t status;

	/* The boot code may have left the FLL on */
	status = Cy_SysClk_FllDisable();
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_ClkPathSetSource(FLL_PATH, CY_SYSCLK_CLKPATH_IN_ECO);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_FllConfigure(ECO_HZ, KHZ(98304), CY_SYSCLK_FLLPLL_OUTPUT_OUTPUT);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_FllEnable(10000U);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_ClkHfSetSource(3U, CY_SYSCLK_CLKHF_IN_CLKPATH0);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_ClkHfSetDivider(3U, CY_SYSCLK_CLKHF_DIVIDE_BY_2);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_ClkHfEnable(3U);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);

	ARG_UNUSED(status);
}
#endif

#if DT_HAS_COMPAT_STATUS_OKAY(infineon_usbfs)
/* The full-speed USB block: 48 MHz on CLK_HF2, and 100 kHz to time bus resets */
static void usbfs_clock_init(void)
{
	static const cy_stc_pll_config_t pll = {
		.inputFreq = CY_SYSCLK_IMO_FREQ, /* the block trims it to the USB host */
		.outputFreq = MHZ(48),
		.lfMode = true,
		.outputMode = CY_SYSCLK_FLLPLL_OUTPUT_AUTO,
	};
	cy_en_sysclk_status_t status;

	status = Cy_SysClk_ClkPathSetSource(USB_PLL_PATH, CY_SYSCLK_CLKPATH_IN_IMO);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_PllConfigure(USB_PLL_PATH, &pll);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_PllEnable(USB_PLL_PATH, 10000U);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);

	status = Cy_SysClk_ClkHfSetSource(USB_CLK_HF, CY_SYSCLK_CLKHF_IN_CLKPATH2);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_ClkHfSetDivider(USB_CLK_HF, CY_SYSCLK_CLKHF_NO_DIVIDE);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_ClkHfEnable(USB_CLK_HF);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);

	/* CLK_PERI (75 MHz) / 750 */
	status = Cy_SysClk_PeriphSetDivider(CY_SYSCLK_DIV_16_BIT, USB_RESET_DIV, 749U);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_PeriphEnableDivider(CY_SYSCLK_DIV_16_BIT, USB_RESET_DIV);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);
	status = Cy_SysClk_PeriphAssignDivider(PCLK_USB_CLOCK_DEV_BRS, CY_SYSCLK_DIV_16_BIT,
					       USB_RESET_DIV);
	__ASSERT_NO_MSG(status == CY_SYSCLK_SUCCESS);

	ARG_UNUSED(status);
}
#endif

void soc_early_init_hook(void)
{
	Cy_PDL_Init(CY_DEVICE_CFG);

	/* The watchdog runs out of reset. */
	Cy_WDT_Unlock();
	Cy_WDT_Disable();

	clock_init();
	/* The library's delays, which time the steps below, go by this */
	SystemCoreClockUpdate();
#if NEEDS_ECO
	eco_init();
#endif
#if DT_HAS_COMPAT_STATUS_OKAY(infineon_fx20_udc)
	usbss_init();
#endif
#if DT_HAS_COMPAT_STATUS_OKAY(infineon_usbfs)
	usbfs_clock_init();
#endif
#if DT_HAS_COMPAT_STATUS_OKAY(infineon_smif)
	smif_clock_init();
#endif
#if NEEDS_AUDIO_CLOCK
	audio_clock_init();
#endif
}
