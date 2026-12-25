/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * ARMv5 exception entry/exit helpers.
 *
 * Same frame as Cortex-A/R with USE_SWITCH: every exception runs in SYS mode
 * on the interrupted context's stack, which holds (from low to high)
 * r0-r3, r12, lr, return pc, spsr. Cortex-A/R builds this with SRSDB/CPS and
 * returns with RFEIA; ARMv5 has neither, so they are emulated here.
 */

#ifndef _ARM9_MACRO_PRIV_INC_
#define _ARM9_MACRO_PRIV_INC_

#include <offsets_short.h>

/* ARMv5 has no TPIDRURO: there is only one CPU, so use _kernel.cpus[0]. */
.macro get_cpu rreg0
	ldr \rreg0, =(_kernel + ___kernel_t_cpus_OFFSET)
.endm

/* Called in exception mode \mode with lr already adjusted to the return address. */
.macro z_arm9_enter_exc mode
	/* SRSDB sp!, #MODE_SYS: push return pc and spsr onto the SYS stack. */
	stmfd sp!, {r0, r1}		/* scratch, on the \mode stack */
	mov r0, lr
	mrs r1, spsr
	msr CPSR_c, #(MODE_SYS | I_BIT)
	stmfd sp!, {r0, r1}		/* SYS stack: [pc, spsr] */
	msr CPSR_c, #(\mode | I_BIT)
	ldmfd sp!, {r0, r1}
	/* CPS #MODE_SYS */
	msr CPSR_c, #(MODE_SYS | I_BIT)
	push {r0-r3, r12, lr}
	mov r0, sp
	get_cpu r2
	ldrb r1, [r2, #_cpu_offset_to_exc_depth]
	add r1, r1, #1
	strb r1, [r2, #_cpu_offset_to_exc_depth]
.endm

#endif /* _ARM9_MACRO_PRIV_INC_ */
