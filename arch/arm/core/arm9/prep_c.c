/*
 * Copyright (c) 2013-2014 Wind River Systems, Inc.
 * Copyright 2024 Arm Limited and/or its affiliates <open-source-office@arm.com>
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * ARMv5 C entry: set up the MMU and caches, memory and the interrupt
 * controller, then start the kernel. Based on the Cortex-A/R version,
 * without TPIDRURO, FPU or MPU setup.
 */

#include <zephyr/kernel.h>
#include <kernel_internal.h>
#include <zephyr/platform/hooks.h>
#include <zephyr/arch/common/xip.h>
#include <zephyr/arch/common/init.h>
#include <zephyr/arch/cache.h>

extern FUNC_NORETURN void z_cstart(void);

#ifdef CONFIG_ARM9_FLAT_MMU
/*
 * Turn the MMU on with the SoC's flat translation table (ARM926EJ-S TRM,
 * ARM DDI 0198D): invalidate the TLB (c8, c7, 0), make domain 0 a manager
 * (c3; the table's sections use domain 0, and a manager is not checked
 * against the AP bits), set the table base (c2, bits [31:14]), then set
 * the M bit of c1. With VA = PA the code doing this keeps running.
 */
static void arm9_mmu_init(void)
{
	uint32_t v;

	BUILD_ASSERT((CONFIG_ARM9_TRANSLATION_TABLE_ADDR & 0x3FFFU) == 0U,
		     "the translation table must be 16 KB aligned");

	__asm__ volatile("mcr p15, 0, %0, c8, c7, 0\n\t"
			 "mcr p15, 0, %1, c3, c0, 0\n\t"
			 "mcr p15, 0, %2, c2, c0, 0"
			 :
			 : "r"(0), "r"(0x3U), "r"(CONFIG_ARM9_TRANSLATION_TABLE_ADDR)
			 : "memory");
	__asm__ volatile("mrc p15, 0, %0, c1, c0, 0" : "=r"(v));
	v |= BIT(0);
	__asm__ volatile("mcr p15, 0, %0, c1, c0, 0" : : "r"(v) : "memory");
}
#endif

FUNC_NORETURN void z_prep_c(void)
{
	soc_prep_hook();

#ifdef CONFIG_ARM9_FLAT_MMU
	arm9_mmu_init();
#endif
#if CONFIG_ARCH_CACHE
	arch_cache_init();
#endif

	arch_bss_zero();
	arch_data_copy();

#ifdef CONFIG_ARM_CUSTOM_INTERRUPT_CONTROLLER
	z_soc_irq_init();
#endif

	z_cstart();
	CODE_UNREACHABLE;
}
