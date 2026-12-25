/*
 * Copyright (c) 2013-2014 Wind River Systems, Inc.
 * Copyright (c) 2020 Stephanos Ioannidis <root@stephanos.io>
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * ARMv5 IRQ wrapper, following the Cortex-A/R USE_SWITCH version.
 */

#include <zephyr/toolchain.h>
#include <zephyr/linker/sections.h>
#include <offsets_short.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/sw_isr_table.h>
#include "macro_priv.inc"

_ASM_FILE_PROLOGUE

GDATA(_sw_isr_table)
GTEXT(_isr_wrapper)
GTEXT(z_arm9_irq_done)

SECTION_FUNC(TEXT, _isr_wrapper)
	sub lr, lr, #4
	z_arm9_enter_exc MODE_IRQ

	/* Count nesting; the outermost level moves to the IRQ stack. */
	get_cpu r2
	ldr r0, [r2, #___cpu_t_nested_OFFSET]
	add r0, r0, #1
	str r0, [r2, #___cpu_t_nested_OFFSET]
	cmp r0, #1
	bhi 1f
	mov r0, sp
	msr CPSR_c, #(MODE_IRQ | I_BIT | F_BIT)
	mov r1, sp
	msr CPSR_c, #(MODE_SYS | I_BIT)
	mov sp, r1
	push {r0}
1:
#ifdef CONFIG_TRACING_ISR
	bl sys_trace_isr_enter
#endif

	bl z_soc_irq_get_active
	push {r0, r1}

	cmp r0, #CONFIG_NUM_IRQS
	bhs spurious_continue		/* unsigned: also catches "none" */

	lsl r0, r0, #3			/* table entries are 8 bytes */
	ldr r1, =_sw_isr_table
	add r1, r1, r0
	ldm r1!, {r0, r3}		/* arg in r0, ISR in r3 */

	msr CPSR_c, #(MODE_SYS)		/* IRQs on (no CPSIE on ARMv5) */
	blx r3
	msr CPSR_c, #(MODE_SYS | I_BIT)	/* IRQs off (no CPSID on ARMv5) */

spurious_continue:
	pop {r0, r1}
	bl z_soc_irq_eoi

#ifdef CONFIG_TRACING_ISR
	bl sys_trace_isr_exit
#endif

z_arm9_irq_done:
	get_cpu r2
	ldr r0, [r2, #___cpu_t_nested_OFFSET]
	sub r0, r0, #1
	str r0, [r2, #___cpu_t_nested_OFFSET]
	cmp r0, #0
	bhi __EXIT_INT

	/* Back on the thread stack; switch threads if the scheduler wants to. */
	pop {r0}
	mov sp, r0

	ldr r1, [r2, #___cpu_t_current_OFFSET]
	push {r1}
	mov r0, #0
	bl z_get_next_switch_handle
	pop {r1}
	cmp r0, #0
	beq __EXIT_INT
	bl z_arm_context_switch

__EXIT_INT:
#ifdef CONFIG_STACK_SENTINEL
	bl z_check_stack_sentinel
#endif
	b z_arm9_exit_exc
