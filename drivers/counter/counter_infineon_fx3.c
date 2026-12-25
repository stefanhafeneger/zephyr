/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon EZ-USB FX3 counter on a complex GPIO structure.
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F):
 * - 8.9.2: complex GPIOs "can also be used as general-purpose timers by the
 *   firmware". The structure here drives no pin: no pin is handed to it.
 * - 10.23.1 PIN_STATUS: ENABLE[31] TIMER_MODE[30:28] (1: fast GPIO clock;
 *   it must not change while ENABLE is set) INTR[27] (write 1 to clear)
 *   INTRMODE[26:24] (7: interrupt on TIMER = 0) MODE[11:8].
 * - 10.23.2-4 PIN_TIMER, PIN_PERIOD, PIN_THRESHOLD: TIMER counts 0..PERIOD.
 * - Table 8-4: TIMER cannot be read; MODE SAMPLENOW copies it into
 *   THRESHOLD, and the structure returns to STATIC (seen in the SDK's
 *   CyU3PGpioComplexSampleNow, which also allows it only from STATIC).
 *
 * So the top value is PERIOD, counter_get_value() is a SAMPLENOW, and the
 * top callback is the TIMER = 0 interrupt. There are no alarm channels: an
 * alarm would need THRESHOLD, which every SAMPLENOW overwrites.
 *
 * The structure is shared with the PWM driver, which refuses it while this
 * node is enabled, and so is the GPIO block's interrupt.
 */

#define DT_DRV_COMPAT infineon_fx3_counter

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/counter.h>
#include <zephyr/irq.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <fx3_gpio_irq.h>

#define GPIO_POWER   0xE00013F4U
#define POWER_RESETN BIT(31)
#define POWER_ACTIVE BIT(0)

#define PIN_STATUS    0x0U
#define PIN_TIMER     0x4U
#define PIN_PERIOD    0x8U
#define PIN_THRESHOLD 0xCU

#define ST_ENABLE           BIT(31)
#define ST_TIMER_MODE_FAST  FIELD_PREP(GENMASK(30, 28), 1U)
#define ST_INTR             BIT(27)
#define ST_INTRMODE_MASK    GENMASK(26, 24)
#define ST_INTRMODE_TIMER_0 FIELD_PREP(ST_INTRMODE_MASK, 7U)
#define ST_MODE_MASK        GENMASK(11, 8)
#define ST_MODE_SAMPLENOW   FIELD_PREP(ST_MODE_MASK, 2U)

/* SAMPLENOW takes a few fast-clock cycles; bound the wait. */
#define SAMPLE_POLLS 1000U

struct counter_fx3_config {
	struct counter_config_info info; /* must be first */
	uintptr_t base;
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
};

struct counter_fx3_data {
	counter_top_callback_t top_cb;
	void *top_user_data;
	uint32_t top;
	uint32_t stopped_at; /* TIMER when stopped: SAMPLENOW needs ENABLE */
	bool running;
};

static inline uintptr_t reg(const struct device *dev, uintptr_t off)
{
	return ((const struct counter_fx3_config *)dev->config)->base + off;
}

/* PIN_STATUS while running, without the write-1-to-clear INTR bit. */
static uint32_t run_status(const struct counter_fx3_data *data)
{
	return ST_ENABLE | ST_TIMER_MODE_FAST | (data->top_cb != NULL ? ST_INTRMODE_TIMER_0 : 0U);
}

/* TIMER of the running structure; IRQs locked. */
static int sample(const struct device *dev, uint32_t *ticks)
{
	struct counter_fx3_data *data = dev->data;

	sys_write32(run_status(data) | ST_MODE_SAMPLENOW, reg(dev, PIN_STATUS));
	for (uint32_t i = 0U; i < SAMPLE_POLLS; i++) {
		if ((sys_read32(reg(dev, PIN_STATUS)) & ST_MODE_MASK) == 0U) {
			*ticks = sys_read32(reg(dev, PIN_THRESHOLD));
			return 0;
		}
	}
	return -EIO;
}

static int counter_fx3_start(const struct device *dev)
{
	struct counter_fx3_data *data = dev->data;
	unsigned int key = irq_lock();

	if (!data->running) {
		/* TIMER_MODE first, with ENABLE clear, then enable. */
		sys_write32(ST_INTR, reg(dev, PIN_STATUS));
		sys_write32(data->top, reg(dev, PIN_PERIOD));
		sys_write32(data->stopped_at, reg(dev, PIN_TIMER));
		sys_write32(ST_TIMER_MODE_FAST, reg(dev, PIN_STATUS));
		sys_write32(run_status(data), reg(dev, PIN_STATUS));
		data->running = true;
	}
	irq_unlock(key);
	return 0;
}

static int counter_fx3_stop(const struct device *dev)
{
	struct counter_fx3_data *data = dev->data;
	unsigned int key = irq_lock();
	int ret = 0;

	if (data->running) {
		ret = sample(dev, &data->stopped_at);
		sys_write32(ST_INTR, reg(dev, PIN_STATUS));
		data->running = false;
	}
	irq_unlock(key);
	return ret;
}

static int counter_fx3_get_value(const struct device *dev, uint32_t *ticks)
{
	struct counter_fx3_data *data = dev->data;
	unsigned int key = irq_lock();
	int ret = 0;

	if (data->running) {
		ret = sample(dev, ticks);
	} else {
		*ticks = data->stopped_at;
	}
	irq_unlock(key);
	return ret;
}

static int counter_fx3_reset(const struct device *dev)
{
	struct counter_fx3_data *data = dev->data;
	unsigned int key = irq_lock();

	data->stopped_at = 0U;
	if (data->running) {
		sys_write32(0U, reg(dev, PIN_TIMER));
	}
	irq_unlock(key);
	return 0;
}

static int counter_fx3_set_value(const struct device *dev, uint32_t ticks)
{
	struct counter_fx3_data *data = dev->data;
	unsigned int key = irq_lock();
	int ret = 0;

	if (ticks > data->top) {
		ret = -EINVAL;
	} else if (data->running) {
		sys_write32(ticks, reg(dev, PIN_TIMER));
	} else {
		data->stopped_at = ticks;
	}
	irq_unlock(key);
	return ret;
}

static int counter_fx3_set_top_value(const struct device *dev, const struct counter_top_cfg *cfg)
{
	struct counter_fx3_data *data = dev->data;
	unsigned int key = irq_lock();
	int ret = 0;
	uint32_t now;

	if (cfg->ticks == 0U) {
		irq_unlock(key);
		return -EINVAL;
	}
	data->top_cb = cfg->callback;
	data->top_user_data = cfg->user_data;
	data->top = cfg->ticks;

	if (!data->running) {
		if ((cfg->flags & COUNTER_TOP_CFG_DONT_RESET) == 0U ||
		    data->stopped_at > cfg->ticks) {
			data->stopped_at = 0U;
		}
		irq_unlock(key);
		return 0;
	}

	sys_write32(cfg->ticks, reg(dev, PIN_PERIOD));
	if ((cfg->flags & COUNTER_TOP_CFG_DONT_RESET) == 0U) {
		sys_write32(0U, reg(dev, PIN_TIMER));
	} else {
		ret = sample(dev, &now);
		if (ret == 0 && now > cfg->ticks) {
			ret = -ETIME;
			if ((cfg->flags & COUNTER_TOP_CFG_RESET_WHEN_LATE) != 0U) {
				sys_write32(0U, reg(dev, PIN_TIMER));
			}
		}
	}
	/* Interrupt on TIMER = 0 only with a callback. */
	sys_write32(run_status(data), reg(dev, PIN_STATUS));
	irq_unlock(key);
	return ret;
}

static uint32_t counter_fx3_get_top_value(const struct device *dev)
{
	return ((struct counter_fx3_data *)dev->data)->top;
}

static uint32_t counter_fx3_get_pending_int(const struct device *dev)
{
	return (sys_read32(reg(dev, PIN_STATUS)) & ST_INTR) != 0U;
}

static uint32_t counter_fx3_get_freq(const struct device *dev)
{
	const struct counter_fx3_config *cfg = dev->config;
	uint32_t rate = 0U;

	(void)clock_control_get_rate(cfg->clock_dev, cfg->clock_subsys, &rate);
	return rate;
}

static void counter_fx3_isr(const void *arg)
{
	const struct device *dev = arg;
	struct counter_fx3_data *data = dev->data;
	uint32_t st = sys_read32(reg(dev, PIN_STATUS));

	if ((st & ST_INTR) == 0U || !data->running) {
		return;
	}
	sys_write32(run_status(data) | ST_INTR, reg(dev, PIN_STATUS));
	if (data->top_cb != NULL) {
		data->top_cb(dev, data->top_user_data);
	}
}

static DEVICE_API(counter, counter_fx3_api) = {
	.start = counter_fx3_start,
	.stop = counter_fx3_stop,
	.get_value = counter_fx3_get_value,
	.reset = counter_fx3_reset,
	.set_value = counter_fx3_set_value,
	.set_top_value = counter_fx3_set_top_value,
	.get_pending_int = counter_fx3_get_pending_int,
	.get_top_value = counter_fx3_get_top_value,
	.get_freq = counter_fx3_get_freq,
};

static int counter_fx3_init(const struct device *dev)
{
	const struct counter_fx3_config *cfg = dev->config;
	struct counter_fx3_data *data = dev->data;
	int ret;

	if (!device_is_ready(cfg->clock_dev)) {
		return -ENODEV;
	}
	ret = clock_control_on(cfg->clock_dev, cfg->clock_subsys);
	if (ret < 0) {
		return ret;
	}
	/* The GPIO block (shared with the GPIO and PWM drivers) may be up already. */
	if ((sys_read32(GPIO_POWER) & POWER_ACTIVE) == 0U) {
		sys_write32(POWER_RESETN, GPIO_POWER);
		while ((sys_read32(GPIO_POWER) & POWER_ACTIVE) == 0U) {
		}
	}
	sys_write32(ST_INTR, reg(dev, PIN_STATUS));
	data->top = cfg->info.max_top_value;
	fx3_gpio_irq_register(FX3_GPIO_IRQ_COUNTER, counter_fx3_isr, dev);
	return 0;
}

#define COUNTER_FX3_INIT(n)                                                                        \
	static const struct counter_fx3_config counter_fx3_config_##n = {                          \
		.info =                                                                            \
			{                                                                          \
				.max_top_value = UINT32_MAX,                                       \
				.flags = COUNTER_CONFIG_INFO_COUNT_UP,                             \
				.channels = 0,                                                     \
			},                                                                         \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_subsys = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, id),                \
	};                                                                                         \
	static struct counter_fx3_data counter_fx3_data_##n;                                       \
	DEVICE_DT_INST_DEFINE(n, counter_fx3_init, NULL, &counter_fx3_data_##n,                    \
			      &counter_fx3_config_##n, POST_KERNEL, CONFIG_COUNTER_INIT_PRIORITY,  \
			      &counter_fx3_api);

DT_INST_FOREACH_STATUS_OKAY(COUNTER_FX3_INIT)
