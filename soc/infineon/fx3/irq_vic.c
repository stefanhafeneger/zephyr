/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * EZ-USB FX3: the interrupt controller is an ARM PL192 VIC (FX3 TRM 10.3).
 */

#include <zephyr/drivers/interrupt_controller/intc_pl192_vic.h>

void z_soc_irq_init(void)
{
	z_vic_irq_init();
}

void z_soc_irq_enable(unsigned int irq)
{
	z_vic_irq_enable(irq);
}

void z_soc_irq_disable(unsigned int irq)
{
	z_vic_irq_disable(irq);
}

int z_soc_irq_is_enabled(unsigned int irq)
{
	return z_vic_irq_is_enabled(irq);
}

void z_soc_irq_priority_set(unsigned int irq, unsigned int prio, unsigned int flags)
{
	z_vic_irq_priority_set(irq, prio, flags);
}

unsigned int z_soc_irq_get_active(void)
{
	return z_vic_irq_get_active();
}

void z_soc_irq_eoi(unsigned int irq)
{
	z_vic_irq_eoi(irq);
}
