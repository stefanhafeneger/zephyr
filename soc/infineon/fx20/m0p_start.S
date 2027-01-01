/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * The chip boots on its Cortex-M0+, with the vector table at the start of
 * flash. All it does here is start the Cortex-M4, which runs Zephyr, and go to
 * sleep.
 */

#include <zephyr/devicetree.h>

/* The end of the RAM set aside for this core; the Cortex-M4 never touches it */
#define M0P_STACK_TOP (DT_REG_ADDR(DT_NODELABEL(m0p_sram)) + DT_REG_SIZE(DT_NODELABEL(m0p_sram)))

/* CPUSS registers */
#define CM4_VECTOR_TABLE_BASE 0x40200200
#define CM4_PWR_CTL           0x40201200

/* CM4_PWR_CTL: the key 0x05FA, power mode 3 (enabled) */
#define CM4_PWR_CTL_ENABLE    0x05FA0003
#define M0P_SCB_SCR           0xE000ED10
#define M0P_SCR_SLEEPDEEP     0x4

	.syntax unified
	.cpu cortex-m0plus
	.thumb

	.section .m0p_vectors, "a"
	.word M0P_STACK_TOP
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
	/*
	 * The chip enters Deep Sleep only when both cores wait in it. This one
	 * never does anything again, so let its wait count as that.
	 */
	ldr r0, =M0P_SCB_SCR
	ldr r1, =M0P_SCR_SLEEPDEEP
	str r1, [r0]
	dsb
1:	wfi
	b 1b

	.thumb_func
	.type m0p_fault, %function
m0p_fault:
	b m0p_fault

	.ltorg
