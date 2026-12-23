/*
 * Copyright (c) 2020 Stephanos Ioannidis <root@stephanos.io>
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * ARMv5 exception handlers and the common exception exit.
 */

#include <zephyr/toolchain.h>
#include <zephyr/linker/sections.h>
#include <offsets_short.h>
#include <zephyr/arch/cpu.h>
#include "macro_priv.inc"

_ASM_FILE_PROLOGUE

GTEXT(z_arm_fault_undef_instruction)
GTEXT(z_arm_fault_prefetch)
GTEXT(z_arm_fault_data)
GTEXT(z_arm_undef_instruction)
GTEXT(z_arm_prefetch_abort)
GTEXT(z_arm_data_abort)
GTEXT(z_arm9_exit_exc)

/*
 * Common exit, in SYS mode with IRQs off, sp at the frame
 * r0-r3, r12, lr, pc, spsr. RFEIA is emulated through IRQ mode, whose lr and
 * spsr are free while IRQs are masked: "movs pc, lr" there restores CPSR
 * from spsr_irq and jumps, in one step.
 */
SECTION_SUBSEC_FUNC(TEXT, _HandlerModeExit, z_arm9_exit_exc)
	get_cpu r2
	ldrb r1, [r2, #_cpu_offset_to_exc_depth]
	sub r1, r1, #1
	strb r1, [r2, #_cpu_offset_to_exc_depth]

	ldr r0, [sp, #24]		/* return pc */
	ldr r1, [sp, #28]		/* spsr */
	msr CPSR_c, #(MODE_IRQ | I_BIT | F_BIT)
	mov lr, r0
	msr SPSR_cxsf, r1
	msr CPSR_c, #(MODE_SYS | I_BIT | F_BIT)
	pop {r0-r3, r12, lr}
	add sp, sp, #8
	msr CPSR_c, #(MODE_IRQ | I_BIT | F_BIT)
	movs pc, lr

SECTION_SUBSEC_FUNC(TEXT, __exc, z_arm_undef_instruction)
	/* ARM state only on this port (no Thumb): the faulting instruction is lr - 4. */
	sub lr, lr, #4
	z_arm9_enter_exc MODE_UND
	bl z_arm_fault_undef_instruction
	b z_arm9_exit_exc

SECTION_SUBSEC_FUNC(TEXT, __exc, z_arm_prefetch_abort)
	sub lr, lr, #4
	z_arm9_enter_exc MODE_ABT
	bl z_arm_fault_prefetch
	b z_arm9_exit_exc

SECTION_SUBSEC_FUNC(TEXT, __exc, z_arm_data_abort)
	sub lr, lr, #8
	z_arm9_enter_exc MODE_ABT
	bl z_arm_fault_data
	b z_arm9_exit_exc
