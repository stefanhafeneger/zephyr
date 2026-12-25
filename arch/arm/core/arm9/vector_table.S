/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * ARMv5 exception vector table.
 *
 * Each entry loads the PC from the address table that follows, so the whole
 * 64-byte block can be copied to the low vectors at 0x0 and still work.
 */

#include <zephyr/toolchain.h>
#include <zephyr/linker/sections.h>

_ASM_FILE_PROLOGUE

GDATA(z_arm9_vectors)
GDATA(z_arm9_vectors_end)

SECTION_SUBSEC_FUNC(exc_vector_table, _vector_table_section, z_arm9_vectors)
	ldr pc, [pc, #24]	/* 0x00 reset */
	ldr pc, [pc, #24]	/* 0x04 undefined instruction */
	ldr pc, [pc, #24]	/* 0x08 SVC */
	ldr pc, [pc, #24]	/* 0x0c prefetch abort */
	ldr pc, [pc, #24]	/* 0x10 data abort */
	ldr pc, [pc, #24]	/* 0x14 reserved */
	ldr pc, [pc, #24]	/* 0x18 IRQ */
	ldr pc, [pc, #24]	/* 0x1c FIQ */

	.word z_arm_reset
	.word z_arm_undef_instruction
	.word z_arm_svc
	.word z_arm_prefetch_abort
	.word z_arm_data_abort
	.word z_irq_spurious
#ifdef CONFIG_GEN_SW_ISR_TABLE
	.word _isr_wrapper
#else
	.word z_irq_spurious
#endif
	.word z_irq_spurious	/* FIQ: unused */
z_arm9_vectors_end:
