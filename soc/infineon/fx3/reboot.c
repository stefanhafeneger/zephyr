/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Reboot by a whole-device soft reset: clearing GCTL_CONTROL.HARD_RESET_N,
 * which the EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F)
 * describes as identical to a hard reset (4.3.5, and PP_INIT in 10.8.2).
 * The boot ROM then boots as after a RESET pin reset, so with USB boot the
 * firmware has to be loaded again.
 *
 * The ROM's warm boot (GCTL_CONTROL.WARM_BOOT) would restart the image
 * without reloading it, but this image runs from RAM and nothing would
 * restore its .data section, so both reboot types do the full reset.
 */

#include <zephyr/arch/cpu.h>
#include <zephyr/irq.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#define GCTL_CONTROL              0xE0050000U
#define GCTL_CONTROL_HARD_RESET_N BIT(31)

void sys_arch_reboot(int type)
{
	ARG_UNUSED(type);

	(void)irq_lock();

	/* The status bits are cleared by writing 0, so write the others back as read. */
	sys_write32(sys_read32(GCTL_CONTROL) & ~GCTL_CONTROL_HARD_RESET_N, GCTL_CONTROL);

	for (;;) {
	}
}
