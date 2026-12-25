/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * ARMv5 idle. ARMv5 has no WFI; the ARM926EJ-S waits for an interrupt with
 * CP15 c7, c0, 4 (ARM926EJ-S TRM, 12.1.1). As on Cortex-A/R, the wait runs
 * with IRQs masked: a pending IRQ still ends it (Linux's cpu_arm926_do_idle
 * is likewise "Called with IRQs disabled"), and is taken once unmasked.
 */

#include <zephyr/kernel.h>
#include <zephyr/tracing/tracing.h>

static ALWAYS_INLINE void arm9_wait_for_interrupt(void)
{
	uint32_t zero = 0;

	__asm__ volatile("mcr p15, 0, %0, c7, c10, 4\n\t" /* drain write buffer */
			 "mcr p15, 0, %0, c7, c0, 4"      /* wait for interrupt */
			 :
			 : "r"(zero)
			 : "memory");
}

void arch_cpu_idle(void)
{
#if defined(CONFIG_SYS_IDLE_HOOKS)
	sys_trace_idle();
#endif
	arm9_wait_for_interrupt();
	arch_irq_unlock(0);
}

void arch_cpu_atomic_idle(unsigned int key)
{
#if defined(CONFIG_SYS_IDLE_HOOKS)
	sys_trace_idle();
#endif
	arm9_wait_for_interrupt();
	arch_irq_unlock(key);
}
