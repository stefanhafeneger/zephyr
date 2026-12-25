/*
 * Copyright (c) 2023 Arm Limited (or its affiliates). All rights reserved.
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * ARMv5 thread switch and SVC handler, following the Cortex-A/R USE_SWITCH
 * version.
 */

#include <zephyr/toolchain.h>
#include <zephyr/linker/sections.h>
#include <zephyr/arch/cpu.h>
#include <offsets_short.h>
#include <zephyr/kernel.h>
#include "macro_priv.inc"

_ASM_FILE_PROLOGUE

GTEXT(z_arm_svc)
GTEXT(z_arm_context_switch)
GTEXT(z_do_kernel_oops)

/* r0 = new thread, r1 = old thread. */
SECTION_FUNC(TEXT, z_arm_context_switch)
	ldr r2, =_thread_offset_to_callee_saved
	add r2, r1, r2
	stm r2, {r4-r11, sp, lr}

	get_cpu r2
	ldrb r3, [r2, #_cpu_offset_to_exc_depth]
	strb r3, [r1, #_thread_offset_to_exception_depth]
	ldrb r3, [r0, #_thread_offset_to_exception_depth]
	strb r3, [r2, #_cpu_offset_to_exc_depth]

	/* Barrier before publishing the switch handle: drain the write buffer. */
	mov r3, #0
	mcr p15, 0, r3, c7, c10, 4
	str r1, [r1, #___thread_t_switch_handle_OFFSET]

#ifdef CONFIG_THREAD_LOCAL_STORAGE
	/* No thread ID register: __aeabi_read_tp reads z_arm_tls_ptr. */
	ldr r3, [r0, #_thread_offset_to_tls]
	ldr r2, =z_arm_tls_ptr
	str r3, [r2]
#endif

	ldr r2, =_thread_offset_to_callee_saved
	add r2, r0, r2
	ldm r2, {r4-r11, sp, lr}

#ifdef CONFIG_INSTRUMENT_THREAD_SWITCHING
	push {lr}
	bl z_thread_mark_switched_in
	pop {lr}
#endif
	bx lr

SECTION_FUNC(TEXT, z_arm_svc)
	z_arm9_enter_exc MODE_SVC

	/* The SVC number is in the instruction before the return address
	 * (ARM state only; lr_svc and spsr_svc are untouched by the entry).
	 */
	msr CPSR_c, #(MODE_SVC | I_BIT)
	ldr r1, [lr, #-4]
	bic r1, r1, #0xff000000
	msr CPSR_c, #(MODE_SYS | I_BIT)

	cmp r1, #_SVC_CALL_RUNTIME_EXCEPT
	beq _oops

#ifdef CONFIG_IRQ_OFFLOAD
	cmp r1, #_SVC_CALL_IRQ_OFFLOAD
	bne inv
	get_cpu r2
	ldr r3, [r2, #___cpu_t_nested_OFFSET]
	add r3, r3, #1
	str r3, [r2, #___cpu_t_nested_OFFSET]
	cmp r3, #1
	bhi 1f
	mov r0, sp
	msr CPSR_c, #(MODE_IRQ | I_BIT | F_BIT)
	mov r1, sp
	msr CPSR_c, #(MODE_SYS | I_BIT)
	mov sp, r1
	push {r0}
1:
	blx z_irq_do_offload
	b z_arm9_irq_done
#endif
	b inv

_oops:
	mov r0, sp
	mov r1, #0
	mov r2, #0
	bl z_do_kernel_oops
	b z_arm9_exit_exc

inv:
	mov r0, #0			/* K_ERR_CPU_EXCEPTION */
	mov r1, sp
	bl z_arm_fatal_error
	b z_arm9_exit_exc
