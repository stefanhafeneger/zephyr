/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The EZ-USB FX3 GPIO block raises one interrupt (VIC source 19, FX3 TRM
 * Table 2-2) for both its simple GPIOs (GPIO_INTR0/1, TRM 10.22.4/5) and its
 * complex GPIO structures (GPIO_INTR, TRM 10.22.6). The simple GPIO driver,
 * the complex GPIO (PWM) driver and the counter driver each register a
 * handler here; the shared vector calls them all.
 */

#ifndef ZEPHYR_SOC_INFINEON_FX3_FX3_GPIO_IRQ_H_
#define ZEPHYR_SOC_INFINEON_FX3_FX3_GPIO_IRQ_H_

enum fx3_gpio_irq_client {
	FX3_GPIO_IRQ_SIMPLE,
	FX3_GPIO_IRQ_COMPLEX,
	FX3_GPIO_IRQ_COUNTER,
	FX3_GPIO_IRQ_CLIENTS,
};

/** Register @p handler for @p client and enable the GPIO block interrupt. */
void fx3_gpio_irq_register(enum fx3_gpio_irq_client client, void (*handler)(const void *arg),
			   const void *arg);

#endif /* ZEPHYR_SOC_INFINEON_FX3_FX3_GPIO_IRQ_H_ */
