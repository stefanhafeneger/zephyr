/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * The chip boots on its Cortex-M0+, with the vector table at the start of
 * flash. All it does here is start the Cortex-M4, which runs Zephyr, and go to
 * sleep.
 */

/* CPUSS registers */
#define CM4_VECTOR_TABLE_BASE 0x40200200
#define CM4_PWR_CTL           0x40201200

/* CM4_PWR_CTL: the key 0x05FA, power mode 3 (enabled) */
#define CM4_PWR_CTL_ENABLE    0x05FA0003

	.syntax unified
	.cpu cortex-m0plus
	.thumb

	.section .m0p_vectors, "a"
	.word m0p_stack_top
	.word m0p_reset
	.word m0p_fault /* NMI */
	.word m0p_fault /* HardFault */

	.section .m0p_text, "ax"
	.balign 4

	.thumb_func
	.type m0p_reset, %function
m0p_reset:
	ldr r0, =CM4_VECTOR_TABLE_BASE
	ldr r1, =_vector_start
	str r1, [r0]
	dsb
	ldr r0, =CM4_PWR_CTL
	ldr r1, =CM4_PWR_CTL_ENABLE
	str r1, [r0]
1:	wfi
	b 1b

	.thumb_func
	.type m0p_fault, %function
m0p_fault:
	b m0p_fault

	.ltorg

	/* Only an exception would use it. */
	.section .noinit.m0p_stack, "aw", %nobits
	.balign 8
	.space 256
m0p_stack_top:
