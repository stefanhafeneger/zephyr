/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * ARMv5 fault handlers: minimal for now, they report a fatal CPU exception.
 * TODO: decode the ARM926EJ-S fault status/address registers.
 */

#include <zephyr/kernel.h>
#include <zephyr/arch/exception.h>
#include <kernel_internal.h>

void z_arm_fault_undef_instruction(struct arch_esf *esf)
{
	z_arm_fatal_error(K_ERR_CPU_EXCEPTION, esf);
}

void z_arm_fault_prefetch(struct arch_esf *esf)
{
	z_arm_fatal_error(K_ERR_CPU_EXCEPTION, esf);
}

void z_arm_fault_data(struct arch_esf *esf)
{
	z_arm_fatal_error(K_ERR_CPU_EXCEPTION, esf);
}
