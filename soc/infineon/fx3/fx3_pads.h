/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Pad settings of the EZ-USB FX3 shared by the GPIO and pin control drivers.
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F):
 *   10.4.4 GCTL_DS (0xE005101C): drive strength per I/O power domain, one
 *          2-bit field for pins in their peripheral function and one for
 *          pins used as GPIO: 0 quarter, 1 three-quarter, 2 half, 3 full.
 *   10.4.5 GCTL_WPU_CFG (0xE0051020, 64 bits): weak pull-up per GPIO.
 *   10.4.6 GCTL_WPD_CFG (0xE0051028, 64 bits): weak pull-down per GPIO.
 *          Pull-up and pull-down must not both be on for one pin.
 * Power domains of the pins: FX3 datasheet (001-52136), Table 7.
 */

#ifndef ZEPHYR_SOC_INFINEON_FX3_FX3_PADS_H_
#define ZEPHYR_SOC_INFINEON_FX3_FX3_PADS_H_

#include <errno.h>
#include <zephyr/irq.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#define FX3_GCTL_DS      0xE005101CU
#define FX3_GCTL_WPU_CFG 0xE0051020U
#define FX3_GCTL_WPD_CFG 0xE0051028U

#define FX3_NUM_PADS 60U

enum fx3_pad_bias {
	FX3_PAD_BIAS_NONE,
	FX3_PAD_BIAS_PULL_UP,
	FX3_PAD_BIAS_PULL_DOWN,
};

/* Bit position of the peripheral-function drive field of @p gpio's domain. */
static inline unsigned int fx3_pad_ds_shift(uint32_t gpio)
{
	if (gpio <= 32U) {
		return 0U; /* VIO1: PDS */
	} else if (gpio <= 45U) {
		return 2U; /* VIO2: S0DS */
	} else if (gpio <= 52U) {
		return 4U; /* VIO3: S1DS */
	} else if (gpio <= 57U) {
		return 6U; /* VIO4: S1LDS */
	}
	return 8U; /* VIO5: I2CDS */
}

/* The GPIO-mode fields sit 10 bits above the peripheral ones (PDS_G..I2CDS_G). */
#define FX3_PAD_DS_GPIO_OFFSET 10U

static inline void fx3_pad_set_bias(uint32_t gpio, enum fx3_pad_bias bias)
{
	uintptr_t off = 4U * (gpio / 32U);
	uint32_t bit = BIT(gpio % 32U);
	unsigned int key = irq_lock();
	uint32_t wpu = sys_read32(FX3_GCTL_WPU_CFG + off) & ~bit;
	uint32_t wpd = sys_read32(FX3_GCTL_WPD_CFG + off) & ~bit;

	/* Turn the old pull off first so both are never on together. */
	sys_write32(wpu, FX3_GCTL_WPU_CFG + off);
	sys_write32(wpd, FX3_GCTL_WPD_CFG + off);
	if (bias == FX3_PAD_BIAS_PULL_UP) {
		sys_write32(wpu | bit, FX3_GCTL_WPU_CFG + off);
	} else if (bias == FX3_PAD_BIAS_PULL_DOWN) {
		sys_write32(wpd | bit, FX3_GCTL_WPD_CFG + off);
	}
	irq_unlock(key);
}

/* Set drive strength @p ds (0-3) of @p gpio's domain, for GPIO or peripheral use. */
static inline void fx3_pad_set_drive(uint32_t gpio, bool as_gpio, uint32_t ds)
{
	unsigned int shift = fx3_pad_ds_shift(gpio) + (as_gpio ? FX3_PAD_DS_GPIO_OFFSET : 0U);
	unsigned int key = irq_lock();

	sys_write32((sys_read32(FX3_GCTL_DS) & ~(3U << shift)) | ((ds & 3U) << shift), FX3_GCTL_DS);
	irq_unlock(key);
}

#endif /* ZEPHYR_SOC_INFINEON_FX3_FX3_PADS_H_ */
