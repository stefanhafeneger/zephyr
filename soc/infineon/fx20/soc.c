/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/init.h>
#include <zephyr/sys/__assert.h>

#include <cy_device.h>
#include <cy_sysclk.h>
#include <cy_syslib.h>
#include <cy_wdt.h>

#define PLL_PATH 1U /* clock path 1 goes through PLL0 */
#define PLL_HZ   CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC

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

void soc_early_init_hook(void)
{
	Cy_PDL_Init(CY_DEVICE_CFG);

	/* The watchdog runs out of reset. */
	Cy_WDT_Unlock();
	Cy_WDT_Disable();

	clock_init();
	SystemCoreClockUpdate();
}
