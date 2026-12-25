/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_SOC_INFINEON_FX3_PM_H_
#define ZEPHYR_SOC_INFINEON_FX3_PM_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/sys/util.h>

/*
 * Suspend (PM_STATE_SUSPEND_TO_IDLE, entered with pm_state_force()) and
 * standby (sys_poweroff()) wakeup sources: GCTL_WAKEUP_EN bits (TRM 10.5.1).
 * The pins wake on a level, set per source in high (GCTL_WAKEUP_POLARITY,
 * 10.5.2: 1 = high, 0 = low); they must be inputs. The PIB pins wake on any
 * change.
 */
#define FX3_PM_WAKE_PIB_CTRL0 BIT(0)
#define FX3_PM_WAKE_PIB_CLK   BIT(2)
#define FX3_PM_WAKE_GPIO34    BIT(3)
#define FX3_PM_WAKE_GPIO47    BIT(4)
#define FX3_PM_WAKE_GPIO44    BIT(5)
#define FX3_PM_WAKE_UART_CTS  BIT(6)
#define FX3_PM_WAKE_USB_DP    BIT(7)
#define FX3_PM_WAKE_USB_DM    BIT(8)
#define FX3_PM_WAKE_USB_VBUS  BIT(11)

void fx3_pm_wakeup_set(uint32_t sources, uint32_t high);

/* GCTL_WAKEUP_EVENT bits (TRM 10.5.3) of the last suspend's wakeup. */
uint32_t fx3_pm_wakeup_events(void);

/* Whether the last suspend did stop the clocks (GCTL_CONTROL.WAKEUP_CLK). */
bool fx3_pm_suspended(void);

#endif /* ZEPHYR_SOC_INFINEON_FX3_PM_H_ */
