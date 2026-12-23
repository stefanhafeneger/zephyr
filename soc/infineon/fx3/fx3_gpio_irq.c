/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/devicetree.h>
#include <zephyr/irq.h>
#include <zephyr/sys/util.h>

#include "fx3_gpio_irq.h"

/* The GPIO, PWM and counter nodes all name the GPIO block's interrupt. */
#if DT_HAS_COMPAT_STATUS_OKAY(infineon_fx3_gpio)
#define GPIO_IRQ_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(infineon_fx3_gpio)
#elif DT_HAS_COMPAT_STATUS_OKAY(infineon_fx3_pwm)
#define GPIO_IRQ_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(infineon_fx3_pwm)
#else
#define GPIO_IRQ_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(infineon_fx3_counter)
#endif

static struct {
	void (*handler)(const void *arg);
	const void *arg;
} clients[FX3_GPIO_IRQ_CLIENTS];

static void fx3_gpio_isr(const void *unused)
{
	ARG_UNUSED(unused);

	for (size_t i = 0; i < ARRAY_SIZE(clients); i++) {
		if (clients[i].handler != NULL) {
			clients[i].handler(clients[i].arg);
		}
	}
}

void fx3_gpio_irq_register(enum fx3_gpio_irq_client client, void (*handler)(const void *arg),
			   const void *arg)
{
	static bool connected;
	unsigned int key = irq_lock();

	clients[client].arg = arg;
	clients[client].handler = handler;
	if (!connected) {
		connected = true;
		IRQ_CONNECT(DT_IRQN(GPIO_IRQ_NODE), DT_IRQ(GPIO_IRQ_NODE, priority), fx3_gpio_isr,
			    NULL, 0);
		irq_enable(DT_IRQN(GPIO_IRQ_NODE));
	}
	irq_unlock(key);
}
