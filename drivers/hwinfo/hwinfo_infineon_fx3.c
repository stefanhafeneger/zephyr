/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Reset cause and device ID of the Infineon EZ-USB FX3.
 *
 * The always-on GCTL_CONTROL register (0xE0050000) keeps sticky flags for
 * the cause of the last hard reset or wakeup: POR (bit 0, power-on or
 * RESET pin, which it does not tell apart), SW_RESET (bit 1, a firmware
 * hard reset through HARD_RESET_N), WDT_RESET (bit 2, the watchdog),
 * WAKEUP_PWR (bit 3, wakeup from standby) and WAKEUP_CLK (bit 4, wakeup
 * from suspend). Hardware sets them; firmware clears them by writing 0. The
 * FX3 Technical Reference Manual (001-76074 Rev. *F) documents them as the
 * shadow bits of PP_INIT (10.8.2); GCTL_CONTROL itself is described only in
 * the FX3 SDK's register header (gctlaon_regs.h).
 *
 * Measured on a CYUSB3KIT-003 booting over USB: POR is set after the RESET
 * pin, but after a HARD_RESET_N software reset and after a watchdog reset
 * all five flags already read 0 in the boot ROM, before any firmware is
 * loaded. Such resets therefore read as no cause at all.
 *
 * Bits 30 (CPU_RESET_N) and 31 (HARD_RESET_N) of the same register reset
 * the device when written 0: every write keeps them at 1.
 *
 * The device ID is 64 bits in eFuses, the low word at 0xE0055010 and the
 * high word at 0xE0055014. Neither the Technical Reference Manual nor the
 * datasheet mentions it; the addresses are from an Infineon moderator on the
 * Infineon Developer Community (thread "FX3 unique ID readout and
 * interpretation", November 2022).
 */

#include <string.h>

#include <zephyr/drivers/hwinfo.h>
#include <zephyr/irq.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#define GCTL_CONTROL      0xE0050000U
#define GCTL_POR          BIT(0)
#define GCTL_SW_RESET     BIT(1)
#define GCTL_WDT_RESET    BIT(2)
#define GCTL_WAKEUP_PWR   BIT(3)
#define GCTL_WAKEUP_CLK   BIT(4)
#define GCTL_CPU_RESET_N  BIT(30)
#define GCTL_HARD_RESET_N BIT(31)
#define GCTL_CAUSES (GCTL_POR | GCTL_SW_RESET | GCTL_WDT_RESET | GCTL_WAKEUP_PWR | GCTL_WAKEUP_CLK)

#define DIE_ID_LO 0xE0055010U
#define DIE_ID_HI 0xE0055014U

ssize_t z_impl_hwinfo_get_device_id(uint8_t *buffer, size_t length)
{
	uint32_t id[2];

	/* Most significant byte first. */
	id[0] = sys_cpu_to_be32(sys_read32(DIE_ID_HI));
	id[1] = sys_cpu_to_be32(sys_read32(DIE_ID_LO));

	length = MIN(length, sizeof(id));
	memcpy(buffer, id, length);

	return length;
}

int z_impl_hwinfo_get_reset_cause(uint32_t *cause)
{
	uint32_t ctl = sys_read32(GCTL_CONTROL);
	uint32_t c = 0U;

	if ((ctl & GCTL_POR) != 0U) {
		c |= RESET_POR | RESET_PIN;
	}
	if ((ctl & GCTL_SW_RESET) != 0U) {
		c |= RESET_SOFTWARE;
	}
	if ((ctl & GCTL_WDT_RESET) != 0U) {
		c |= RESET_WATCHDOG;
	}
	if ((ctl & (GCTL_WAKEUP_PWR | GCTL_WAKEUP_CLK)) != 0U) {
		c |= RESET_LOW_POWER_WAKE;
	}
	*cause = c;
	return 0;
}

int z_impl_hwinfo_clear_reset_cause(void)
{
	unsigned int key = irq_lock();
	uint32_t ctl = sys_read32(GCTL_CONTROL);

	sys_write32((ctl & ~GCTL_CAUSES) | GCTL_CPU_RESET_N | GCTL_HARD_RESET_N, GCTL_CONTROL);
	irq_unlock(key);
	return 0;
}

int z_impl_hwinfo_get_supported_reset_cause(uint32_t *supported)
{
	*supported = RESET_POR | RESET_PIN | RESET_SOFTWARE | RESET_WATCHDOG | RESET_LOW_POWER_WAKE;
	return 0;
}
