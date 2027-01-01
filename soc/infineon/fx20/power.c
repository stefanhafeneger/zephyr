/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * System Deep Sleep as PM_STATE_SUSPEND_TO_IDLE (architecture reference manual
 * 002-36077, 19.2.5). The high-speed clocks stop, and with them the system
 * timer and USB, so it is entered only with pm_state_force(), and left by an
 * interrupt that works in Deep Sleep, such as a GPIO or MCWDT one. Kernel time
 * stands still meanwhile. There is no power-off: the datasheet (002-33684, 2.4.2)
 * lists no Hibernate mode. While a debugger is attached the chip only reaches
 * Sleep.
 */

#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/pm.h>
#include <zephyr/pm/policy.h>

#include <cmsis_core.h>
#include <cy_sysclk.h>
#include <cy_syspm.h>

/* Takes an FLL or PLL fed by the crystal off it before, and puts it back after */
static cy_stc_syspm_callback_params_t clock_params;
static cy_stc_syspm_callback_t clock_callback = {
	.callback = Cy_SysClk_DeepSleepCallback,
	.type = CY_SYSPM_DEEPSLEEP,
	.callbackParams = &clock_params,
};

void pm_state_set(enum pm_state state, uint8_t substate_id)
{
	ARG_UNUSED(substate_id);

	if (state != PM_STATE_SUSPEND_TO_IDLE) {
		return;
	}
	/* A pending interrupt ends the wait only with BASEPRI open: mask with PRIMASK */
	__disable_irq();
	irq_unlock(0);
	(void)Cy_SysPm_CpuEnterDeepSleep(CY_SYSPM_WAIT_FOR_INTERRUPT);
}

void pm_state_exit_post_ops(enum pm_state state, uint8_t substate_id)
{
	ARG_UNUSED(state);
	ARG_UNUSED(substate_id);

	__enable_irq();
}

static int fx20_pm_init(void)
{
	(void)Cy_SysPm_RegisterCallback(&clock_callback);
	pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_IDLE, PM_ALL_SUBSTATES);

	return 0;
}

SYS_INIT(fx20_pm_init, PRE_KERNEL_1, 0);
