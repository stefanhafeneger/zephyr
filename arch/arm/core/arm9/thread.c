/*
 * Copyright (c) 2013-2014 Wind River Systems, Inc.
 * Copyright (c) 2021 Lexmark International, Inc.
 * Copyright 2025 Arm Limited and/or its affiliates <open-source-office@arm.com>
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * ARMv5 thread creation. Based on the Cortex-A/R USE_SWITCH version, without
 * userspace, MPU guards or FPU (none of which the ARM926EJ-S port has yet).
 */

#include <zephyr/kernel.h>
#include <kernel_internal.h>

extern void z_arm9_exit_exc(void);

void arch_new_thread(struct k_thread *thread, k_thread_stack_t *stack, char *stack_ptr,
		     k_thread_entry_t entry, void *p1, void *p2, void *p3)
{
	struct __basic_sf *iframe;

	ARG_UNUSED(stack);

	/* The first switch to the thread "returns" from an exception into
	 * z_thread_entry(entry, p1, p2, p3).
	 */
	iframe = Z_STACK_PTR_TO_FRAME(struct __basic_sf, stack_ptr);
	iframe->pc = (uint32_t)z_thread_entry;
	iframe->a1 = (uint32_t)entry;
	iframe->a2 = (uint32_t)p1;
	iframe->a3 = (uint32_t)p2;
	iframe->a4 = (uint32_t)p3;
	/* SYS mode, ARM state, IRQs on. (ARMv5 has no A bit, unlike Cortex-A/R.) */
	iframe->xpsr = MODE_SYS;

	thread->callee_saved.psp = (uint32_t)iframe;
	thread->arch.basepri = 0;

	thread->switch_handle = thread;
	thread->arch.exception_depth = 1;
	thread->callee_saved.lr = (uint32_t)z_arm9_exit_exc;
}

int arch_coprocessors_disable(struct k_thread *thread)
{
	ARG_UNUSED(thread);

	/* No FPU or other coprocessor state on the ARM926EJ-S port. */
	return -ENOTSUP;
}
