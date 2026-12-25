/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief ARM PrimeCell PL192 Vectored Interrupt Controller (VIC)
 *
 * Used through CONFIG_ARM_CUSTOM_INTERRUPT_CONTROLLER: the SoC's z_soc_irq_*
 * hooks forward to these functions.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_INTERRUPT_CONTROLLER_INTC_PL192_VIC_H_
#define ZEPHYR_INCLUDE_DRIVERS_INTERRUPT_CONTROLLER_INTC_PL192_VIC_H_

/** Initialize the VIC: all sources disabled, routed to IRQ, lowest priority. */
void z_vic_irq_init(void);

/** Enable interrupt source @p irq. */
void z_vic_irq_enable(unsigned int irq);

/** Disable interrupt source @p irq. */
void z_vic_irq_disable(unsigned int irq);

/** Return nonzero if interrupt source @p irq is enabled. */
int z_vic_irq_is_enabled(unsigned int irq);

/** Set the priority of @p irq; 0 is the highest, 15 the lowest. */
void z_vic_irq_priority_set(unsigned int irq, unsigned int prio, unsigned int flags);

/** Acknowledge and return the active interrupt, or CONFIG_NUM_IRQS if none. */
unsigned int z_vic_irq_get_active(void);

/** Signal the end of the interrupt returned by z_vic_irq_get_active(). */
void z_vic_irq_eoi(unsigned int irq);

#endif /* ZEPHYR_INCLUDE_DRIVERS_INTERRUPT_CONTROLLER_INTC_PL192_VIC_H_ */
