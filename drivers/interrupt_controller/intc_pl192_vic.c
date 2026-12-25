/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * ARM PrimeCell PL192 Vectored Interrupt Controller (VIC).
 *
 * Register offsets: PrimeCell PL192 VIC Technical Reference Manual, as also
 * listed for the EZ-USB FX3 in its Technical Reference Manual (001-76074
 * Rev. *F), section 10.3.
 *
 * All sources are routed to IRQ (none to FIQ). Each VECTADDR(x) holds x + 1,
 * so reading VICADDRESS returns the active source + 1, and 0 means none.
 */

#define DT_DRV_COMPAT arm_pl192_vic

#include <zephyr/arch/cpu.h>
#include <zephyr/devicetree.h>
#include <zephyr/irq.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <zephyr/drivers/interrupt_controller/intc_pl192_vic.h>

BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1, "exactly one PL192 VIC is supported");

#define VIC_BASE DT_INST_REG_ADDR(0)

#define VIC_INT_SELECT       (VIC_BASE + 0x00CU) /* 1 = FIQ, 0 = IRQ */
#define VIC_INT_ENABLE       (VIC_BASE + 0x010U) /* read: enabled; write 1: enable */
#define VIC_INT_EN_CLEAR     (VIC_BASE + 0x014U) /* write 1: disable */
#define VIC_SW_PRIORITY_MASK (VIC_BASE + 0x024U) /* bit n = 1: priority n unmasked */
#define VIC_VECT_ADDR(x)     (VIC_BASE + 0x100U + 4U * (x))
#define VIC_VECT_PRIORITY(x) (VIC_BASE + 0x200U + 4U * (x))
#define VIC_ADDRESS          (VIC_BASE + 0xF00U) /* read: take active; write: done */

#define VIC_NUM_SOURCES     32U
#define VIC_LOWEST_PRIORITY 15U

BUILD_ASSERT(CONFIG_NUM_IRQS <= VIC_NUM_SOURCES, "the PL192 has 32 interrupt sources");

void z_vic_irq_init(void)
{
	sys_write32(0xFFFFFFFFU, VIC_INT_EN_CLEAR);
	sys_write32(0U, VIC_INT_SELECT);

	/*
	 * A source read from VICADDRESS stays in service, holding off the
	 * same and lower priorities, until VICADDRESS is written (FX3 TRM
	 * 10.3.10). An image started without a reset, from a debugger or a
	 * warm reboot, can find one left by an interrupt that was cut off:
	 * one write per priority level ends them all, as Linux's
	 * vic_clear_interrupts() does.
	 */
	for (unsigned int i = 0; i <= VIC_LOWEST_PRIORITY; i++) {
		sys_write32(0U, VIC_ADDRESS);
	}

	for (unsigned int i = 0; i < CONFIG_NUM_IRQS; i++) {
		sys_write32(i + 1U, VIC_VECT_ADDR(i));
		sys_write32(VIC_LOWEST_PRIORITY, VIC_VECT_PRIORITY(i));
	}

	sys_write32(BIT_MASK(VIC_LOWEST_PRIORITY + 1U), VIC_SW_PRIORITY_MASK);
}

void z_vic_irq_enable(unsigned int irq)
{
	sys_write32(BIT(irq), VIC_INT_ENABLE);
}

void z_vic_irq_disable(unsigned int irq)
{
	sys_write32(BIT(irq), VIC_INT_EN_CLEAR);
}

int z_vic_irq_is_enabled(unsigned int irq)
{
	return (sys_read32(VIC_INT_ENABLE) & BIT(irq)) != 0U;
}

void z_vic_irq_priority_set(unsigned int irq, unsigned int prio, unsigned int flags)
{
	ARG_UNUSED(flags);

	/* VECTPRIORITY may only be changed while the source is disabled. */
	bool enabled = z_vic_irq_is_enabled(irq);

	z_vic_irq_disable(irq);
	sys_write32(MIN(prio, VIC_LOWEST_PRIORITY), VIC_VECT_PRIORITY(irq));
	if (enabled) {
		z_vic_irq_enable(irq);
	}
}

unsigned int z_vic_irq_get_active(void)
{
	uint32_t vector = sys_read32(VIC_ADDRESS);

	return (vector != 0U) ? (vector - 1U) : CONFIG_NUM_IRQS;
}

void z_vic_irq_eoi(unsigned int irq)
{
	ARG_UNUSED(irq);

	sys_write32(0U, VIC_ADDRESS);
}
