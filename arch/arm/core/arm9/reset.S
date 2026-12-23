/*
 * Copyright (c) 2013-2014 Wind River Systems, Inc.
 * Copyright (c) 2019 Stephanos Ioannidis <root@stephanos.io>
 * Copyright 2024 Arm Limited and/or its affiliates <open-source-office@arm.com>
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * ARMv5 (ARM926EJ-S) reset entry.
 *
 * FX3 specifics follow the EZ-USB FX3 Technical Reference Manual
 * (001-76074 Rev. *F), sections 2.3.1.3 and 2.3.1.6:
 * - the TCMs are disabled at reset and must be enabled by the firmware;
 * - the high vectors (0xFFFF0000) are hard-wired to the boot ROM, so the
 *   firmware uses the low vectors at 0x0, which lie in the ITCM.
 */

#include <zephyr/toolchain.h>
#include <zephyr/linker/sections.h>
#include <zephyr/arch/cpu.h>

_ASM_FILE_PROLOGUE

GTEXT(z_arm_reset)
GTEXT(__start)
GDATA(z_interrupt_stacks)
GDATA(z_arm_svc_stack)
GDATA(z_arm_sys_stack)
GDATA(z_arm_fiq_stack)
GDATA(z_arm_abort_stack)
GDATA(z_arm_undef_stack)

/* CP15 c9 TCM region registers: base | size | enable (TRM 2.3.1.6). */
#define ITCM_REGION	0x00000015	/* base 0x0, 16 KB, enabled */
#define DTCM_REGION	0x10000011	/* base 0x10000000, 8 KB, enabled */

/* CP15 c1 control register: V bit selects the high vectors. */
#define SCTLR_V		(1 << 13)
/* M (MMU), C (DCache) and I (ICache) bits: arch_cache_init() sets them. */
#define SCTLR_MCI	((1 << 0) | (1 << 2) | (1 << 12))

SECTION_SUBSEC_FUNC(TEXT, _reset_section, z_arm_reset)
SECTION_SUBSEC_FUNC(TEXT, _reset_section, __start)
	/* SVC mode, IRQ and FIQ off. */
	msr CPSR_c, #(MODE_SVC | I_BIT | F_BIT)

	/*
	 * Start with the MMU and caches off, invalidated, whatever ran before
	 * (a debugger load does not reset the CPU): invalidate the ICache and
	 * DCache (c7, c7, 0) and the TLB (c8, c7, 0), ARM DDI 0198D Tables 2-18
	 * and 2-19, as the FX3 SDK's startup code does.
	 */
	mov r0, #0
	mcr p15, 0, r0, c7, c7, 0
	mcr p15, 0, r0, c8, c7, 0
	mrc p15, 0, r0, c1, c0, 0
	ldr r1, =SCTLR_MCI
	bic r0, r0, r1
	mcr p15, 0, r0, c1, c0, 0

	/* Enable the TCMs. */
	ldr r0, =ITCM_REGION
	mcr p15, 0, r0, c9, c1, 1
	ldr r0, =DTCM_REGION
	mcr p15, 0, r0, c9, c1, 0

	/* Copy the vector table to 0x0 (ITCM). */
	ldr r0, =z_arm9_vectors
	ldr r1, =z_arm9_vectors_end
	mov r2, #0
1:	ldr r3, [r0], #4
	str r3, [r2], #4
	cmp r0, r1
	blo 1b

	/* Use the low vectors. */
	mrc p15, 0, r0, c1, c0, 0
	bic r0, r0, #SCTLR_V
	mcr p15, 0, r0, c1, c0, 0

	/* Stacks for each mode, all with IRQ and FIQ off. */
	msr CPSR_c, #(MODE_FIQ | I_BIT | F_BIT)
	ldr sp, =(z_arm_fiq_stack + CONFIG_ARMV5_FIQ_STACK_SIZE)
	msr CPSR_c, #(MODE_IRQ | I_BIT | F_BIT)
	ldr sp, =(z_interrupt_stacks + CONFIG_ISR_STACK_SIZE)
	msr CPSR_c, #(MODE_ABT | I_BIT | F_BIT)
	ldr sp, =(z_arm_abort_stack + CONFIG_ARMV5_EXCEPTION_STACK_SIZE)
	msr CPSR_c, #(MODE_UND | I_BIT | F_BIT)
	ldr sp, =(z_arm_undef_stack + CONFIG_ARMV5_EXCEPTION_STACK_SIZE)
	msr CPSR_c, #(MODE_SVC | I_BIT | F_BIT)
	ldr sp, =(z_arm_svc_stack + CONFIG_ARMV5_SVC_STACK_SIZE)
	msr CPSR_c, #(MODE_SYS | I_BIT | F_BIT)
	ldr sp, =(z_arm_sys_stack + CONFIG_ARMV5_SYS_STACK_SIZE)

#if defined(CONFIG_SOC_RESET_HOOK)
	bl soc_reset_hook
#endif

	/* Continue in C, in SYS mode, like Cortex-A/R. */
	ldr r0, =z_prep_c
	bx r0
