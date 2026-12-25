/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * Infineon EZ-USB FX3 simple GPIO.
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F):
 *   8.9.3.1   setup order: fast clock (from the clock controller), then reset
 *             release and wait for ACTIVE
 *   10.4.2    GCTL_GPIO_SIMPLE0/1: per-pin override to simple GPIO
 *   10.4.3    GCTL_GPIO_COMPLEX0/1: per-pin override to complex GPIO, cleared
 *             here so that a pin last used by the PWM driver is a simple GPIO
 *   10.22.1   GPIO_SIMPLE(x): ENABLE[31] INTR[27] INTRMODE[26:24] INPUT_EN[6]
 *             DRIVE_HI_EN[5] DRIVE_LO_EN[4] IN_VALUE[1] OUT_VALUE[0]
 *             INTR is set by hardware on an edge and cleared by writing 1, so
 *             read-modify-writes must leave it out.
 *   10.22.4/5 GPIO_INTR0/1: pending INTR bits for GPIO0-31 and GPIO32-60
 *   10.22.8   GPIO_POWER: RESETN[31] ACTIVE[0]
 *   10.4.4-6  GCTL_DS, GCTL_WPU_CFG, GCTL_WPD_CFG: drive strength and weak
 *             pulls (see soc/infineon/fx3/fx3_pads.h)
 *
 * Open drain and open source use DRIVE_HI_EN and DRIVE_LO_EN separately: an
 * open-drain output drives only low, an open-source output only high.
 *
 * Each controller instance covers up to 32 consecutive GPIOs; its reg is the
 * GPIO_SIMPLE register of its first pin. All instances share the GPIO
 * block's interrupt (VIC source 19), which is connected once.
 */

#define DT_DRV_COMPAT infineon_fx3_gpio

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_utils.h>
#include <zephyr/dt-bindings/gpio/infineon-fx3-gpio.h>
#include <zephyr/irq.h>
#include <zephyr/sys/sys_io.h>

#include <fx3_gpio_irq.h>
#include <fx3_pads.h>

#define GCTL_GPIO_SIMPLE0  0xE005100CU
#define GCTL_GPIO_COMPLEX0 0xE0051014U
#define GPIO_POWER         0xE00013F4U
#define GPIO_SIMPLE_BASE   0xE0001100U
#define GPIO_INTR0         0xE00013E0U

#define POWER_RESETN BIT(31)
#define POWER_ACTIVE BIT(0)

#define SIMPLE_ENABLE        BIT(31)
#define SIMPLE_INTR          BIT(27)
#define SIMPLE_INTRMODE_MASK (7U << 24)
#define SIMPLE_INTRMODE(m)   ((uint32_t)(m) << 24)
#define INTRMODE_NONE        0U
#define INTRMODE_RISING      1U
#define INTRMODE_FALLING     2U
#define INTRMODE_BOTH        3U
#define INTRMODE_LOW         4U
#define INTRMODE_HIGH        5U
#define SIMPLE_INPUT_EN      BIT(6)
#define SIMPLE_DRIVE_HI_EN   BIT(5)
#define SIMPLE_DRIVE_LO_EN   BIT(4)
#define SIMPLE_IN_VALUE      BIT(1)
#define SIMPLE_OUT_VALUE     BIT(0)

struct gpio_fx3_config {
	struct gpio_driver_config common; /* must be first */
	uintptr_t base;                   /* GPIO_SIMPLE register of pin 0 of this port */
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
};

struct gpio_fx3_data {
	struct gpio_driver_data common; /* must be first */
	sys_slist_t callbacks;
};

static inline uintptr_t pin_reg(const struct device *dev, gpio_pin_t pin)
{
	const struct gpio_fx3_config *cfg = dev->config;

	return cfg->base + 4U * pin;
}

static inline uint32_t first_gpio(const struct device *dev)
{
	const struct gpio_fx3_config *cfg = dev->config;

	return (cfg->base - GPIO_SIMPLE_BASE) / 4U;
}

static int gpio_fx3_pin_configure(const struct device *dev, gpio_pin_t pin, gpio_flags_t flags)
{
	uint32_t gpio = first_gpio(dev) + pin;
	uintptr_t ovr = GCTL_GPIO_SIMPLE0 + 4U * (gpio / 32U);
	uintptr_t cplx = GCTL_GPIO_COMPLEX0 + 4U * (gpio / 32U);
	uint32_t val = 0U;
	uint32_t drive = FIELD_GET(FX3_GPIO_DRIVE_MASK, flags);
	enum fx3_pad_bias bias = FX3_PAD_BIAS_NONE;

	if ((flags & GPIO_PULL_UP) != 0U && (flags & GPIO_PULL_DOWN) != 0U) {
		return -EINVAL;
	}
	if (drive > 4U) {
		return -EINVAL;
	}
	if ((flags & GPIO_PULL_UP) != 0U) {
		bias = FX3_PAD_BIAS_PULL_UP;
	} else if ((flags & GPIO_PULL_DOWN) != 0U) {
		bias = FX3_PAD_BIAS_PULL_DOWN;
	}

	if ((flags & (GPIO_INPUT | GPIO_OUTPUT)) != 0U) {
		val = SIMPLE_ENABLE;
	}
	if ((flags & GPIO_INPUT) != 0U) {
		val |= SIMPLE_INPUT_EN;
	}
	if ((flags & GPIO_OUTPUT) != 0U) {
		if ((flags & GPIO_SINGLE_ENDED) == 0U) {
			val |= SIMPLE_DRIVE_HI_EN | SIMPLE_DRIVE_LO_EN;
		} else if ((flags & GPIO_LINE_OPEN_DRAIN) != 0U) {
			val |= SIMPLE_DRIVE_LO_EN;
		} else {
			val |= SIMPLE_DRIVE_HI_EN;
		}
		if ((flags & GPIO_OUTPUT_INIT_HIGH) != 0U) {
			val |= SIMPLE_OUT_VALUE;
		} else if ((flags & GPIO_OUTPUT_INIT_LOW) == 0U) {
			val |= sys_read32(pin_reg(dev, pin)) & SIMPLE_OUT_VALUE;
		}
	}

	fx3_pad_set_bias(gpio, bias);
	if (drive != 0U) {
		fx3_pad_set_drive(gpio, true, drive - 1U);
	}

	unsigned int key = irq_lock();

	/* Keep the pin's interrupt mode. */
	val |= sys_read32(pin_reg(dev, pin)) & SIMPLE_INTRMODE_MASK;
	sys_write32(sys_read32(cplx) & ~BIT(gpio % 32U), cplx);
	sys_write32(sys_read32(ovr) | BIT(gpio % 32U), ovr);
	sys_write32(val, pin_reg(dev, pin));
	irq_unlock(key);

	return 0;
}

static int gpio_fx3_port_get_raw(const struct device *dev, gpio_port_value_t *value)
{
	const struct gpio_fx3_config *cfg = dev->config;
	gpio_port_value_t v = 0U;

	for (gpio_pin_t pin = 0U; pin < 32U; pin++) {
		if ((cfg->common.port_pin_mask & BIT(pin)) != 0U &&
		    (sys_read32(pin_reg(dev, pin)) & SIMPLE_IN_VALUE) != 0U) {
			v |= BIT(pin);
		}
	}
	*value = v;
	return 0;
}

static int gpio_fx3_port_set_masked_raw(const struct device *dev, gpio_port_pins_t mask,
					gpio_port_value_t value)
{
	const struct gpio_fx3_config *cfg = dev->config;
	unsigned int key = irq_lock();

	mask &= cfg->common.port_pin_mask;
	for (gpio_pin_t pin = 0U; mask != 0U; pin++, mask >>= 1) {
		if ((mask & 1U) != 0U) {
			uintptr_t reg = pin_reg(dev, pin);
			uint32_t r = sys_read32(reg) & ~(SIMPLE_OUT_VALUE | SIMPLE_INTR);

			sys_write32(r | (((value >> pin) & 1U) ? SIMPLE_OUT_VALUE : 0U), reg);
		}
	}
	irq_unlock(key);
	return 0;
}

static int gpio_fx3_port_set_bits_raw(const struct device *dev, gpio_port_pins_t pins)
{
	return gpio_fx3_port_set_masked_raw(dev, pins, pins);
}

static int gpio_fx3_port_clear_bits_raw(const struct device *dev, gpio_port_pins_t pins)
{
	return gpio_fx3_port_set_masked_raw(dev, pins, 0U);
}

static int gpio_fx3_port_toggle_bits(const struct device *dev, gpio_port_pins_t pins)
{
	const struct gpio_fx3_config *cfg = dev->config;
	unsigned int key = irq_lock();

	pins &= cfg->common.port_pin_mask;
	for (gpio_pin_t pin = 0U; pins != 0U; pin++, pins >>= 1) {
		if ((pins & 1U) != 0U) {
			uintptr_t reg = pin_reg(dev, pin);

			sys_write32((sys_read32(reg) & ~SIMPLE_INTR) ^ SIMPLE_OUT_VALUE, reg);
		}
	}
	irq_unlock(key);
	return 0;
}

static int gpio_fx3_pin_interrupt_configure(const struct device *dev, gpio_pin_t pin,
					    enum gpio_int_mode mode, enum gpio_int_trig trig)
{
	uint32_t intrmode;

	if (mode == GPIO_INT_MODE_DISABLED) {
		intrmode = INTRMODE_NONE;
	} else if (mode == GPIO_INT_MODE_EDGE) {
		intrmode = (trig == GPIO_INT_TRIG_BOTH)   ? INTRMODE_BOTH
			   : (trig == GPIO_INT_TRIG_HIGH) ? INTRMODE_RISING
							  : INTRMODE_FALLING;
	} else if (trig == GPIO_INT_TRIG_HIGH) {
		intrmode = INTRMODE_HIGH;
	} else if (trig == GPIO_INT_TRIG_LOW) {
		intrmode = INTRMODE_LOW;
	} else {
		return -ENOTSUP;
	}

	uintptr_t reg = pin_reg(dev, pin);
	unsigned int key = irq_lock();
	uint32_t r = sys_read32(reg) & ~(SIMPLE_INTRMODE_MASK | SIMPLE_INTR);

	/* Set the new mode, then drop any edge recorded before it. */
	sys_write32(r | SIMPLE_INTRMODE(intrmode), reg);
	sys_write32(r | SIMPLE_INTRMODE(intrmode) | SIMPLE_INTR, reg);
	irq_unlock(key);

	return 0;
}

static int gpio_fx3_manage_callback(const struct device *dev, struct gpio_callback *callback,
				    bool set)
{
	struct gpio_fx3_data *data = dev->data;

	return gpio_manage_callback(&data->callbacks, callback, set);
}

#define GPIO_FX3_CHECK_IRQ(n)                                                                      \
	BUILD_ASSERT(DT_INST_IRQN(n) == DT_INST_IRQN(0),                                           \
		     "all FX3 GPIO instances share one interrupt");
DT_INST_FOREACH_STATUS_OKAY(GPIO_FX3_CHECK_IRQ)

#define GPIO_FX3_DEV(n) DEVICE_DT_INST_GET(n),
static const struct device *const gpio_fx3_devs[] = {DT_INST_FOREACH_STATUS_OKAY(GPIO_FX3_DEV)};

static void gpio_fx3_isr(const void *arg)
{
	ARG_UNUSED(arg);

	for (size_t i = 0; i < ARRAY_SIZE(gpio_fx3_devs); i++) {
		const struct device *dev = gpio_fx3_devs[i];
		const struct gpio_fx3_config *cfg = dev->config;
		struct gpio_fx3_data *data = dev->data;
		uint32_t first = first_gpio(dev);
		uint32_t pending = sys_read32(GPIO_INTR0 + 4U * (first / 32U)) >> (first % 32U);

		pending &= cfg->common.port_pin_mask;
		for (gpio_pin_t pin = 0U; pin < 32U; pin++) {
			if ((pending & BIT(pin)) != 0U) {
				uintptr_t reg = pin_reg(dev, pin);

				sys_write32(sys_read32(reg) | SIMPLE_INTR, reg); /* W1C */
			}
		}
		if (pending != 0U) {
			gpio_fire_callbacks(&data->callbacks, dev, pending);
		}
	}
}

static DEVICE_API(gpio, gpio_fx3_api) = {
	.pin_configure = gpio_fx3_pin_configure,
	.port_get_raw = gpio_fx3_port_get_raw,
	.port_set_masked_raw = gpio_fx3_port_set_masked_raw,
	.port_set_bits_raw = gpio_fx3_port_set_bits_raw,
	.port_clear_bits_raw = gpio_fx3_port_clear_bits_raw,
	.port_toggle_bits = gpio_fx3_port_toggle_bits,
	.pin_interrupt_configure = gpio_fx3_pin_interrupt_configure,
	.manage_callback = gpio_fx3_manage_callback,
};

static int gpio_fx3_init(const struct device *dev)
{
	const struct gpio_fx3_config *cfg = dev->config;

	if (!device_is_ready(cfg->clock_dev)) {
		return -ENODEV;
	}

	int ret = clock_control_on(cfg->clock_dev, cfg->clock_subsys);

	if (ret < 0) {
		return ret;
	}

	/* The GPIO block is shared by all instances; bring it up once. */
	if ((sys_read32(GPIO_POWER) & POWER_ACTIVE) == 0U) {
		sys_write32(POWER_RESETN, GPIO_POWER);
		while ((sys_read32(GPIO_POWER) & POWER_ACTIVE) == 0U) {
		}
	}

	/* One interrupt for the whole block, shared with the complex GPIOs. */
	fx3_gpio_irq_register(FX3_GPIO_IRQ_SIMPLE, gpio_fx3_isr, NULL);
	return 0;
}

#define GPIO_FX3_INIT(n)                                                                           \
	static const struct gpio_fx3_config gpio_fx3_config_##n = {                                \
		.common = {.port_pin_mask = GPIO_PORT_PIN_MASK_FROM_DT_INST(n)},                   \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_subsys = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, id),                \
	};                                                                                         \
	static struct gpio_fx3_data gpio_fx3_data_##n;                                             \
	DEVICE_DT_INST_DEFINE(n, gpio_fx3_init, NULL, &gpio_fx3_data_##n, &gpio_fx3_config_##n,    \
			      PRE_KERNEL_1, CONFIG_GPIO_INIT_PRIORITY, &gpio_fx3_api);

DT_INST_FOREACH_STATUS_OKAY(GPIO_FX3_INIT)
