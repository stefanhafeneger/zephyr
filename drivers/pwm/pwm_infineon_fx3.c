/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon EZ-USB FX3 PWM on the complex GPIOs.
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F):
 * - 4.1 / 8.9.2: eight complex GPIO structures (PIN 0-7). Structure n can
 *   serve one pin of GPIO n, n + 8, n + 16, ...; a pin is handed to its
 *   structure with GCTL_GPIO_COMPLEX0/1 (10.4.3, 0xE0051014), and taken from
 *   the simple GPIOs by clearing its bit in GCTL_GPIO_SIMPLE0/1 (10.4.2).
 * - 10.23.1 PIN_STATUS (0xE0001000 + 16 * n): ENABLE[31] TIMER_MODE[30:28]
 *   (1: fast GPIO clock) INTR[27] INTRMODE[26:24] MODE[11:8] (0 STATIC,
 *   5 PWM) INPUT_EN[6] DRIVE_HI_EN[5] DRIVE_LO_EN[4] IN_VALUE[1]
 *   OUT_VALUE[0]. TIMER_MODE must not change while ENABLE is set.
 * - 10.23.2-4 PIN_TIMER, PIN_PERIOD, PIN_THRESHOLD: TIMER counts 0..PERIOD
 *   (PERIOD >= 1). In PWM mode (Table 8-4) the output toggles when TIMER = 0
 *   and again when TIMER = THRESHOLD.
 *
 * So a period of N cycles is PERIOD = N - 1, and a pulse of P cycles is
 * THRESHOLD = P, with OUT_VALUE = 0 (normal) or 1 (inverted) before the
 * first toggle. 0 % and 100 % duty cycles are the STATIC mode at the
 * inactive or active level. The channel is the GPIO number (0-60); the
 * timer runs from the GPIO fast clock. A structure that an enabled counter
 * node (infineon,fx3-counter) uses is refused with -EBUSY.
 *
 * Single pulses (PWM_FX3_FLAG_PULSE_NOW and PWM_FX3_FLAG_PULSE in
 * <zephyr/drivers/pwm/pwm_infineon_fx3.h>) use the PULSENOW and PULSE modes
 * of Table 8-4, which return to STATIC after one pulse. PULSENOW toggles at
 * once and sets TIMER = 0; PULSE toggles when TIMER next reaches 0, so a
 * pulse at the end of the period, D = period - pulse cycles away, starts
 * TIMER at 2^32 - D on a free running timer (PERIOD = 0xFFFFFFFF). Both
 * toggle back at TIMER = THRESHOLD. The TOGGLE
 * mode is not offered: a 50 % PWM gives the same output.
 *
 * Capture (CONFIG_PWM_CAPTURE) uses the measure modes of Table 8-4 on a free
 * running timer (PERIOD = 0xFFFFFFFF), with an interrupt on the measured
 * edge (INTRMODE, 10.23.1; pending structures in GPIO_INTR, 10.22.6):
 * - period: MEASURE_POS (MEASURE_NEG if inverted) latches TIMER into
 *   THRESHOLD at each active edge; the period is the difference of two.
 * - pulse: MEASURE_HIGH (MEASURE_LOW if inverted) leaves the pulse width in
 *   THRESHOLD at its trailing edge.
 * - both: MEASURE_ANY latches every edge; IN_VALUE tells which one it was.
 * Single captures stop after the first result. Each edge costs an
 * interrupt, so this suits signals up to some tens of kHz.
 */

#define DT_DRV_COMPAT infineon_fx3_pwm

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/pwm/pwm_infineon_fx3.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#ifdef CONFIG_PWM_CAPTURE
#include <fx3_gpio_irq.h>
#endif

LOG_MODULE_REGISTER(pwm_infineon_fx3, CONFIG_PWM_LOG_LEVEL);

#define GCTL_GPIO_SIMPLE0  0xE005100CU
#define GCTL_GPIO_COMPLEX0 0xE0051014U
#define GPIO_POWER         0xE00013F4U
#define GPIO_INTR          0xE00013E8U

#define PIN_STATUS    0x0U
#define PIN_TIMER     0x4U
#define PIN_PERIOD    0x8U
#define PIN_THRESHOLD 0xCU

#define ST_ENABLE         BIT(31)
#define ST_TIMER_MODE(m)  FIELD_PREP(GENMASK(30, 28), (m))
#define TIMER_MODE_FAST   1U
#define ST_MODE(m)        FIELD_PREP(GENMASK(11, 8), (m))
#define MODE_STATIC       0U
#define MODE_PULSENOW     3U
#define MODE_PULSE        4U
#define MODE_PWM          5U
#define ST_INTR           BIT(27)
#define ST_INTRMODE(m)    FIELD_PREP(GENMASK(26, 24), (m))
#define INTRMODE_POS      1U
#define INTRMODE_NEG      2U
#define INTRMODE_ANY      3U
#define MODE_MEASURE_LOW  6U
#define MODE_MEASURE_HIGH 7U
#define MODE_MEASURE_NEG  10U
#define MODE_MEASURE_POS  11U
#define MODE_MEASURE_ANY  12U
#define ST_INPUT_EN       BIT(6)
#define ST_IN_VALUE       BIT(1)
#define ST_DRIVE_HI_EN    BIT(5)
#define ST_DRIVE_LO_EN    BIT(4)
#define ST_OUT_VALUE      BIT(0)

#define POWER_RESETN BIT(31)
#define POWER_ACTIVE BIT(0)

#define NUM_SLOTS 8U
#define NUM_GPIOS 61U
#define NO_GPIO   0xFFU

/* Structures used by enabled counter nodes (infineon,fx3-counter). */
#define COUNTER_SLOT(node) BIT((DT_REG_ADDR(node) - DT_INST_REG_ADDR(0)) / 16U) |
#define COUNTER_SLOTS      (DT_FOREACH_STATUS_OKAY(infineon_fx3_counter, COUNTER_SLOT) 0U)

struct pwm_fx3_config {
	uintptr_t base;
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
};

#ifdef CONFIG_PWM_CAPTURE
struct pwm_fx3_capture {
	pwm_capture_callback_handler_t cb;
	void *user_data;
	pwm_flags_t flags;
	bool enabled;
	bool have_start; /* an active edge was seen */
	bool have_end;   /* ... and the trailing edge after it (both) */
	uint32_t start;  /* TIMER at the last active edge */
	uint32_t end;    /* TIMER at the trailing edge after it (both) */
};
#endif

struct pwm_fx3_data {
	uint8_t owner[NUM_SLOTS]; /* GPIO using each structure, or NO_GPIO */
	pwm_flags_t flags[NUM_SLOTS];
	bool running[NUM_SLOTS]; /* in PWM mode with the current polarity */
#ifdef CONFIG_PWM_CAPTURE
	struct pwm_fx3_capture cap[NUM_SLOTS];
#endif
};

static inline uintptr_t slot_reg(const struct device *dev, uint32_t slot, uintptr_t off)
{
	const struct pwm_fx3_config *cfg = dev->config;

	return cfg->base + 16U * slot + off;
}

/* Hand @p gpio to its complex structure: complex override on, simple off. */
static void claim_pin(uint32_t gpio)
{
	uintptr_t off = 4U * (gpio / 32U);
	uint32_t bit = BIT(gpio % 32U);

	sys_write32(sys_read32(GCTL_GPIO_SIMPLE0 + off) & ~bit, GCTL_GPIO_SIMPLE0 + off);
	sys_write32(sys_read32(GCTL_GPIO_COMPLEX0 + off) | bit, GCTL_GPIO_COMPLEX0 + off);
}

static void set_static(const struct device *dev, uint32_t slot, bool level)
{
	sys_write32(0U, slot_reg(dev, slot, PIN_STATUS));
	sys_write32(ST_ENABLE | ST_MODE(MODE_STATIC) | ST_DRIVE_HI_EN | ST_DRIVE_LO_EN |
			    (level ? ST_OUT_VALUE : 0U),
		    slot_reg(dev, slot, PIN_STATUS));
}

/* Take structure channel % 8 for @p channel. IRQs locked. */
static int claim_slot(struct pwm_fx3_data *data, uint32_t channel)
{
	uint32_t slot = channel % NUM_SLOTS;

	if ((COUNTER_SLOTS & BIT(slot)) != 0U) {
		LOG_ERR("GPIO%u: complex structure %u is used by a counter", channel, slot);
		return -EBUSY;
	}
	if (data->owner[slot] != NO_GPIO && data->owner[slot] != channel) {
		LOG_ERR("GPIO%u: complex structure %u is used by GPIO%u", channel, slot,
			data->owner[slot]);
		return -EBUSY;
	}
	if (data->owner[slot] == NO_GPIO) {
		data->owner[slot] = (uint8_t)channel;
		data->running[slot] = false;
		claim_pin(channel);
	}
	return 0;
}

static inline bool capturing(const struct pwm_fx3_data *data, uint32_t slot)
{
#ifdef CONFIG_PWM_CAPTURE
	return data->cap[slot].enabled;
#else
	ARG_UNUSED(data);
	ARG_UNUSED(slot);
	return false;
#endif
}

/* One pulse of @p pulse cycles, now or after @p delay cycles. IRQs locked. */
static void start_pulse(const struct device *dev, uint32_t slot, bool now, uint32_t delay,
			uint32_t pulse, bool inverted)
{
	uint32_t st = ST_TIMER_MODE(TIMER_MODE_FAST) | ST_DRIVE_HI_EN | ST_DRIVE_LO_EN |
		      (inverted ? ST_OUT_VALUE : 0U);

	sys_write32(0U, slot_reg(dev, slot, PIN_STATUS));
	sys_write32(now ? 0U : (uint32_t)(0U - delay), slot_reg(dev, slot, PIN_TIMER));
	sys_write32(UINT32_MAX, slot_reg(dev, slot, PIN_PERIOD));
	sys_write32(pulse, slot_reg(dev, slot, PIN_THRESHOLD));
	/* TIMER_MODE first, with ENABLE clear; PULSENOW only while enabled. */
	sys_write32(st, slot_reg(dev, slot, PIN_STATUS));
	if (now) {
		sys_write32(st | ST_ENABLE, slot_reg(dev, slot, PIN_STATUS));
		sys_write32(st | ST_ENABLE | ST_MODE(MODE_PULSENOW),
			    slot_reg(dev, slot, PIN_STATUS));
	} else {
		sys_write32(st | ST_ENABLE | ST_MODE(MODE_PULSE), slot_reg(dev, slot, PIN_STATUS));
	}
}

static int pwm_fx3_set_cycles(const struct device *dev, uint32_t channel, uint32_t period_cycles,
			      uint32_t pulse_cycles, pwm_flags_t flags)
{
	struct pwm_fx3_data *data = dev->data;
	uint32_t slot = channel % NUM_SLOTS;
	bool inverted = (flags & PWM_POLARITY_INVERTED) != 0U;
	pwm_flags_t pulse_flags = flags & (PWM_FX3_FLAG_PULSE_NOW | PWM_FX3_FLAG_PULSE);

	if (channel >= NUM_GPIOS) {
		return -EINVAL;
	}
	if ((flags & ~(PWM_POLARITY_MASK | pulse_flags)) != 0U ||
	    pulse_flags == (PWM_FX3_FLAG_PULSE_NOW | PWM_FX3_FLAG_PULSE)) {
		return -ENOTSUP;
	}
	if (pulse_flags != 0U) {
		/* pwm_set_cycles() has already checked pulse <= period. */
		if (pulse_cycles == 0U ||
		    (pulse_flags == PWM_FX3_FLAG_PULSE && pulse_cycles == period_cycles)) {
			return -EINVAL;
		}
	}
	/*
	 * Otherwise a period below 2 cycles (PIN_PERIOD must be at least 1) has a
	 * pulse of 0 or the whole period, which is a static level; that includes
	 * pwm_set_cycles(.., 0, 0, ..).
	 */

	unsigned int key = irq_lock();
	int ret = claim_slot(data, channel);

	if (ret == 0 && IS_ENABLED(CONFIG_PWM_CAPTURE) && capturing(data, slot)) {
		ret = -EBUSY;
	}
	if (ret < 0) {
		irq_unlock(key);
		return ret;
	}

	if (pulse_flags != 0U) {
		start_pulse(dev, slot, pulse_flags == PWM_FX3_FLAG_PULSE_NOW,
			    period_cycles - pulse_cycles, pulse_cycles, inverted);
		data->running[slot] = false;
	} else if (pulse_cycles == 0U || pulse_cycles == period_cycles) {
		/* 0 % or 100 %: hold the inactive or active level. */
		set_static(dev, slot, (pulse_cycles != 0U) != inverted);
		data->running[slot] = false;
	} else if (data->running[slot] && data->flags[slot] == flags) {
		/* Running: update in place, as CyU3PGpioComplexUpdate does. */
		sys_write32(pulse_cycles, slot_reg(dev, slot, PIN_THRESHOLD));
		sys_write32(period_cycles - 1U, slot_reg(dev, slot, PIN_PERIOD));
	} else {
		sys_write32(0U, slot_reg(dev, slot, PIN_STATUS));
		sys_write32(0U, slot_reg(dev, slot, PIN_TIMER));
		sys_write32(period_cycles - 1U, slot_reg(dev, slot, PIN_PERIOD));
		sys_write32(pulse_cycles, slot_reg(dev, slot, PIN_THRESHOLD));
		/* TIMER_MODE first, with ENABLE clear, then enable. */
		uint32_t st = ST_TIMER_MODE(TIMER_MODE_FAST) | ST_MODE(MODE_PWM) | ST_DRIVE_HI_EN |
			      ST_DRIVE_LO_EN | (inverted ? ST_OUT_VALUE : 0U);

		sys_write32(st, slot_reg(dev, slot, PIN_STATUS));
		sys_write32(st | ST_ENABLE, slot_reg(dev, slot, PIN_STATUS));
		data->running[slot] = true;
	}
	data->flags[slot] = flags;
	irq_unlock(key);

	return 0;
}

static int pwm_fx3_get_cycles_per_sec(const struct device *dev, uint32_t channel, uint64_t *cycles)
{
	const struct pwm_fx3_config *cfg = dev->config;
	uint32_t rate;

	if (channel >= NUM_GPIOS) {
		return -EINVAL;
	}

	int ret = clock_control_get_rate(cfg->clock_dev, cfg->clock_subsys, &rate);

	if (ret == 0) {
		*cycles = rate;
	}
	return ret;
}

#ifdef CONFIG_PWM_CAPTURE
static int pwm_fx3_configure_capture(const struct device *dev, uint32_t channel, pwm_flags_t flags,
				     pwm_capture_callback_handler_t cb, void *user_data)
{
	struct pwm_fx3_data *data = dev->data;
	uint32_t slot = channel % NUM_SLOTS;

	if (channel >= NUM_GPIOS || cb == NULL) {
		return -EINVAL;
	}
	if ((flags & PWM_CAPTURE_TYPE_MASK) == 0U) {
		return -EINVAL;
	}

	unsigned int key = irq_lock();
	int ret = claim_slot(data, channel);

	if (ret == 0 && data->cap[slot].enabled) {
		ret = -EBUSY;
	}
	if (ret == 0) {
		data->cap[slot].cb = cb;
		data->cap[slot].user_data = user_data;
		data->cap[slot].flags = flags;
	}
	irq_unlock(key);
	return ret;
}

static int pwm_fx3_enable_capture(const struct device *dev, uint32_t channel)
{
	struct pwm_fx3_data *data = dev->data;
	uint32_t slot = channel % NUM_SLOTS;

	if (channel >= NUM_GPIOS) {
		return -EINVAL;
	}

	unsigned int key = irq_lock();
	struct pwm_fx3_capture *cap = &data->cap[slot];

	if (data->owner[slot] != channel || cap->cb == NULL) {
		irq_unlock(key);
		return -EINVAL; /* not configured */
	}
	if (cap->enabled) {
		irq_unlock(key);
		return -EBUSY;
	}

	bool inv = (cap->flags & PWM_POLARITY_INVERTED) != 0U;
	uint32_t mode, intr;

	switch (cap->flags & PWM_CAPTURE_TYPE_MASK) {
	case PWM_CAPTURE_TYPE_PERIOD:
		mode = inv ? MODE_MEASURE_NEG : MODE_MEASURE_POS;
		intr = inv ? INTRMODE_NEG : INTRMODE_POS;
		break;
	case PWM_CAPTURE_TYPE_PULSE:
		/* The width is in THRESHOLD at the pulse's trailing edge. */
		mode = inv ? MODE_MEASURE_LOW : MODE_MEASURE_HIGH;
		intr = inv ? INTRMODE_POS : INTRMODE_NEG;
		break;
	default:
		mode = MODE_MEASURE_ANY;
		intr = INTRMODE_ANY;
		break;
	}

	cap->have_start = false;
	cap->have_end = false;
	data->running[slot] = false;
	sys_write32(0U, slot_reg(dev, slot, PIN_STATUS));
	sys_write32(0U, slot_reg(dev, slot, PIN_TIMER));
	sys_write32(UINT32_MAX, slot_reg(dev, slot, PIN_PERIOD));
	sys_write32(0U, slot_reg(dev, slot, PIN_THRESHOLD));

	uint32_t st =
		ST_TIMER_MODE(TIMER_MODE_FAST) | ST_INTRMODE(intr) | ST_MODE(mode) | ST_INPUT_EN;

	sys_write32(st | ST_INTR, slot_reg(dev, slot, PIN_STATUS)); /* clear a stale INTR */
	sys_write32(st | ST_ENABLE, slot_reg(dev, slot, PIN_STATUS));
	cap->enabled = true;
	irq_unlock(key);
	return 0;
}

static void stop_capture(const struct device *dev, uint32_t slot)
{
	struct pwm_fx3_data *data = dev->data;

	sys_write32(ST_INTR, slot_reg(dev, slot, PIN_STATUS)); /* disable, clear INTR */
	data->cap[slot].enabled = false;
}

static int pwm_fx3_disable_capture(const struct device *dev, uint32_t channel)
{
	struct pwm_fx3_data *data = dev->data;
	uint32_t slot = channel % NUM_SLOTS;

	if (channel >= NUM_GPIOS || data->owner[slot] != channel) {
		return -EINVAL;
	}

	unsigned int key = irq_lock();

	stop_capture(dev, slot);
	irq_unlock(key);
	return 0;
}

/* One edge on a capturing structure. IRQs locked (ISR). */
static void capture_edge(const struct device *dev, uint32_t slot, uint32_t st)
{
	struct pwm_fx3_data *data = dev->data;
	struct pwm_fx3_capture *cap = &data->cap[slot];
	uint32_t thr = sys_read32(slot_reg(dev, slot, PIN_THRESHOLD));
	uint32_t type = cap->flags & PWM_CAPTURE_TYPE_MASK;
	bool inv = (cap->flags & PWM_POLARITY_INVERTED) != 0U;
	uint32_t period = 0U, pulse = 0U;
	bool report = false;

	if (type == PWM_CAPTURE_TYPE_PULSE) {
		pulse = thr;
		report = true;
	} else if (type == PWM_CAPTURE_TYPE_PERIOD) {
		if (cap->have_start) {
			period = thr - cap->start; /* the timer wraps after 2^32 cycles */
			report = true;
		}
		cap->start = thr;
		cap->have_start = true;
	} else {
		/* Both: the level now tells which edge this was. */
		bool active_edge = ((st & ST_IN_VALUE) != 0U) != inv;

		if (active_edge) {
			if (cap->have_start && cap->have_end) {
				period = thr - cap->start;
				pulse = cap->end - cap->start;
				report = true;
			}
			cap->start = thr;
			cap->have_start = true;
			cap->have_end = false;
		} else if (cap->have_start) {
			cap->end = thr;
			cap->have_end = true;
		}
	}

	if (report) {
		uint32_t channel = data->owner[slot];

		if ((cap->flags & PWM_CAPTURE_MODE_MASK) == PWM_CAPTURE_MODE_SINGLE) {
			stop_capture(dev, slot);
		}
		cap->cb(dev, channel, period, pulse, 0, cap->user_data);
	}
}

static void pwm_fx3_isr(const void *arg)
{
	const struct device *dev = arg;
	uint32_t pending = sys_read32(GPIO_INTR) & BIT_MASK(NUM_SLOTS);

	for (uint32_t slot = 0U; slot < NUM_SLOTS; slot++) {
		if ((pending & BIT(slot)) == 0U) {
			continue;
		}

		uintptr_t reg = slot_reg(dev, slot, PIN_STATUS);
		uint32_t st = sys_read32(reg);

		sys_write32(st, reg); /* INTR is write-1-to-clear */
		if (capturing(dev->data, slot)) {
			capture_edge(dev, slot, st);
		}
	}
}
#endif /* CONFIG_PWM_CAPTURE */

static DEVICE_API(pwm, pwm_fx3_api) = {
	.set_cycles = pwm_fx3_set_cycles,
	.get_cycles_per_sec = pwm_fx3_get_cycles_per_sec,
#ifdef CONFIG_PWM_CAPTURE
	.configure_capture = pwm_fx3_configure_capture,
	.enable_capture = pwm_fx3_enable_capture,
	.disable_capture = pwm_fx3_disable_capture,
#endif
};

static int pwm_fx3_init(const struct device *dev)
{
	const struct pwm_fx3_config *cfg = dev->config;
	struct pwm_fx3_data *data = dev->data;

	if (!device_is_ready(cfg->clock_dev)) {
		return -ENODEV;
	}

	int ret = clock_control_on(cfg->clock_dev, cfg->clock_subsys);

	if (ret < 0) {
		return ret;
	}

	/* The GPIO block (shared with the simple GPIO driver) may be up already. */
	if ((sys_read32(GPIO_POWER) & POWER_ACTIVE) == 0U) {
		sys_write32(POWER_RESETN, GPIO_POWER);
		while ((sys_read32(GPIO_POWER) & POWER_ACTIVE) == 0U) {
		}
	}

	for (uint32_t s = 0U; s < NUM_SLOTS; s++) {
		data->owner[s] = NO_GPIO;
	}
#ifdef CONFIG_PWM_CAPTURE
	fx3_gpio_irq_register(FX3_GPIO_IRQ_COMPLEX, pwm_fx3_isr, dev);
#endif
	return 0;
}

#define PWM_FX3_INIT(n)                                                                            \
	static const struct pwm_fx3_config pwm_fx3_config_##n = {                                  \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_subsys = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, id),                \
	};                                                                                         \
	static struct pwm_fx3_data pwm_fx3_data_##n;                                               \
	DEVICE_DT_INST_DEFINE(n, pwm_fx3_init, NULL, &pwm_fx3_data_##n, &pwm_fx3_config_##n,       \
			      POST_KERNEL, CONFIG_PWM_INIT_PRIORITY, &pwm_fx3_api);

DT_INST_FOREACH_STATUS_OKAY(PWM_FX3_INIT)
