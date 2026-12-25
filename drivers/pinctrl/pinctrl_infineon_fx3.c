/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon EZ-USB FX3 pin control.
 *
 * The serial peripherals share GPIO46-57, and one field selects the function
 * of all twelve pins at once: GCTL_IOMATRIX.S1CFG[10:8] (FX3 TRM 10.4.1):
 *   0 GPIO, 1 GPIO + UART, 2 GPIO + SPI, 3 GPIO + I2S, 4 UART + SPI + I2S,
 *   5 PIB_DQ + UART + I2S.
 * The pin functions for each setting are the last six columns of Table 7 in
 * the FX3 datasheet (001-52136), whose headings name the same combinations.
 *
 * Each requested pin function is remembered; the driver selects the setting
 * that provides all functions requested so far, preferring the one that
 * leaves the most pins as GPIO. It also clears the pins' simple-GPIO override
 * (GCTL_GPIO_SIMPLE1, TRM 10.4.2), which would otherwise keep them GPIOs.
 *
 * FX3_FUNC_GPIF selects a pin's GPIF II function. GPIO0-29 have it unless
 * overridden as GPIOs, so only their override (GCTL_GPIO_SIMPLE0) is
 * cleared. GPIO33-44 are PIB_DQ16-27 with GCTL_IOMATRIX.S0CFG[4] set, which
 * also switches GPIO45 (no GPIF function) away from GPIO unless overridden;
 * the GPIO driver sets the override for every pin it configures. GPIO46-49
 * are PIB_DQ28-31 only with S1CFG 5, chosen as above.
 *
 * bias-pull-up/-down/-disable set each pin's weak pulls (GCTL_WPU_CFG and
 * GCTL_WPD_CFG, TRM 10.4.5/10.4.6); drive-strength sets the peripheral
 * drive strength of the pin's I/O power domain (GCTL_DS, TRM 10.4.4), which
 * all pins of that domain share.
 */

#define DT_DRV_COMPAT infineon_fx3_pinctrl

#include <errno.h>
#include <string.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <fx3_pads.h>

#define IOMATRIX            (DT_INST_REG_ADDR(0) + 0x0U)
#define GPIO_SIMPLE0        (DT_INST_REG_ADDR(0) + 0x4U) /* override for GPIO0-31 */
#define GPIO_SIMPLE1        (DT_INST_REG_ADDR(0) + 0x8U) /* override for GPIO32-60 */
#define IOMATRIX_S0CFG      BIT(4)
#define IOMATRIX_S1CFG_MASK GENMASK(10, 8)

#define FIRST_GPIO 46U
#define NUM_PINS   12U
#define NUM_CFGS   6U

#define G       0 /* plain GPIO */
#define UART(f) FX3_FUNC_UART_##f
#define SPI(f)  FX3_FUNC_SPI_##f
#define I2S(f)  FX3_FUNC_I2S_##f
#define DQ      FX3_FUNC_GPIF /* PIB_DQ28-31 */

/* Pins outside GPIO46-57 with a GPIF II function. */
#define GPIF_LAST_CORE_GPIO 29U /* PIB_DQ0-15, PIB_CLK, PIB_CTL0-12 */
#define GPIF_FIRST_S0_GPIO  33U /* PIB_DQ16-27 with S0CFG */
#define GPIF_LAST_S0_GPIO   44U

/* Function of GPIO46 + i under S1CFG = 0 ... 5. */
/* clang-format off */
static const uint8_t pin_func[NUM_PINS][NUM_CFGS] = {
	/*        0  1          2          3          4          5         */
	/* 46 */ {G, G,         G,         G,         UART(RTS), DQ},
	/* 47 */ {G, G,         G,         G,         UART(CTS), DQ},
	/* 48 */ {G, G,         G,         G,         UART(TX),  DQ},
	/* 49 */ {G, G,         G,         G,         UART(RX),  DQ},
	/* 50 */ {G, G,         G,         G,         I2S(CLK),  I2S(CLK)},
	/* 51 */ {G, G,         G,         G,         I2S(SD),   I2S(SD)},
	/* 52 */ {G, G,         G,         G,         I2S(WS),   I2S(WS)},
	/* 53 */ {G, UART(RTS), SPI(SCK),  G,         SPI(SCK),  UART(RTS)},
	/* 54 */ {G, UART(CTS), SPI(SSN),  I2S(CLK),  SPI(SSN),  UART(CTS)},
	/* 55 */ {G, UART(TX),  SPI(MISO), I2S(SD),   SPI(MISO), UART(TX)},
	/* 56 */ {G, UART(RX),  SPI(MOSI), I2S(WS),   SPI(MOSI), UART(RX)},
	/* 57 */ {G, G,         G,         I2S(MCLK), I2S(MCLK), I2S(MCLK)},
};
/* clang-format on */

static struct k_spinlock lock;
static uint8_t claimed[NUM_PINS]; /* requested function per pin, 0 = none */

static int pick_cfg(const uint8_t *want)
{
	int best = -1;
	unsigned int best_gpios = 0U;

	for (unsigned int cfg = 0U; cfg < NUM_CFGS; cfg++) {
		unsigned int gpios = 0U;
		bool ok = true;

		for (unsigned int i = 0U; i < NUM_PINS; i++) {
			if (want[i] != 0U && pin_func[i][cfg] != want[i]) {
				ok = false;
				break;
			}
			gpios += (pin_func[i][cfg] == G) ? 1U : 0U;
		}
		if (ok && (best < 0 || gpios > best_gpios)) {
			best = (int)cfg;
			best_gpios = gpios;
		}
	}
	return best;
}

int pinctrl_configure_pins(const pinctrl_soc_pin_t *pins, uint8_t pin_cnt, uintptr_t reg)
{
	ARG_UNUSED(reg);

	uint8_t want[NUM_PINS];
	uint32_t override0_clear = 0U;
	uint32_t override_clear = 0U;
	bool s0cfg = false;
	int ret = 0;

	k_spinlock_key_t key = k_spin_lock(&lock);

	memcpy(want, claimed, sizeof(want));
	for (uint8_t n = 0U; n < pin_cnt; n++) {
		uint32_t gpio = FX3_PINMUX_GPIO(pins[n].pinmux);
		uint32_t func = FX3_PINMUX_FUNC(pins[n].pinmux);

		if (func == FX3_FUNC_GPIF && gpio <= GPIF_LAST_CORE_GPIO) {
			override0_clear |= BIT(gpio);
			continue;
		}
		if (func == FX3_FUNC_GPIF && gpio >= GPIF_FIRST_S0_GPIO &&
		    gpio <= GPIF_LAST_S0_GPIO) {
			s0cfg = true;
			override_clear |= BIT(gpio - 32U);
			continue;
		}
		if (gpio < FIRST_GPIO || gpio >= FIRST_GPIO + NUM_PINS || func == 0U) {
			ret = -EINVAL;
			goto out;
		}
		want[gpio - FIRST_GPIO] = (uint8_t)func;
		override_clear |= BIT(gpio - 32U);
	}

	int cfg = pick_cfg(want);

	if (cfg < 0) {
		ret = -ENOTSUP; /* no setting provides all requested functions */
		goto out;
	}

	memcpy(claimed, want, sizeof(claimed));
	sys_write32((sys_read32(IOMATRIX) & ~IOMATRIX_S1CFG_MASK) |
			    FIELD_PREP(IOMATRIX_S1CFG_MASK, (uint32_t)cfg) |
			    (s0cfg ? IOMATRIX_S0CFG : 0U),
		    IOMATRIX);
	sys_write32(sys_read32(GPIO_SIMPLE0) & ~override0_clear, GPIO_SIMPLE0);
	sys_write32(sys_read32(GPIO_SIMPLE1) & ~override_clear, GPIO_SIMPLE1);

	for (uint8_t n = 0U; n < pin_cnt; n++) {
		uint32_t gpio = FX3_PINMUX_GPIO(pins[n].pinmux);

		fx3_pad_set_bias(gpio, (enum fx3_pad_bias)pins[n].bias);
		if (pins[n].drive != 0U) {
			fx3_pad_set_drive(gpio, false, pins[n].drive - 1U);
		}
	}

out:
	k_spin_unlock(&lock, key);
	return ret;
}
