/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon EZ-USB FX3 watchdog: GCTL watchdog timer 1 in reset mode.
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F):
 * - 10.5.5 GCTL_WATCHDOG_CS: MODE1[9:8] (2 = full chip reset when
 *   COUNTER & ~((~0) << BITS1) == 0, 3 = disabled), INTR1[10] and INTR0[2]
 *   (write 1 to clear), BITS1[15:11], BACKUP_CLK[31] and
 *   BACKUP_DIVIDER[30:16]. With BACKUP_CLK set both timers run from the
 *   reference clock divided by (BACKUP_DIVIDER + 1), otherwise from the
 *   32768 Hz CLKIN_32 input.
 * - 10.5.7 GCTL_WATCHDOG_TIMER1: the down-counter. Writes need 100 us
 *   between them and must not repeat a value (write x, x - 1, x, ...).
 *
 * Timer 0 in the same CS register is the system timer (infineon,fx3-timer).
 * CS is changed with interrupts locked, and INTR0 is written as 0 so that a
 * pending system timer interrupt is not cleared.
 *
 * The counter is loaded with the timeout in counts and BITS1 is the smallest
 * width that holds it, so the low BITS1 bits first become zero when the
 * counter reaches zero: the timeout is exact. The reset is a whole chip
 * reset, after which the boot ROM runs.
 */

#define DT_DRV_COMPAT infineon_fx3_watchdog

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/irq.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#define WDT_CS       DT_INST_REG_ADDR_BY_NAME(0, cs)
#define WDT_COUNTER  DT_INST_REG_ADDR_BY_NAME(0, counter)
#define REF_CLOCK_HZ DT_INST_PROP_BY_PHANDLE(0, clocks, clock_frequency)
#define CLKIN_32_HZ  32768U

#define CS_INTR0               BIT(2)
#define CS_MODE1_MASK          GENMASK(9, 8)
#define CS_MODE1(m)            FIELD_PREP(CS_MODE1_MASK, (m))
#define CS_MODE1_RESET         2U
#define CS_MODE1_DISABLE       3U
#define CS_INTR1               BIT(10)
#define CS_BITS1_MASK          GENMASK(15, 11)
#define CS_BITS1(n)            FIELD_PREP(CS_BITS1_MASK, (n))
#define CS_BACKUP_DIVIDER_MASK GENMASK(30, 16)
#define CS_BACKUP_CLK          BIT(31)

/* BITS1 is 5 bits wide, so the longest timeout is 2^31 - 1 counts. */
#define MAX_COUNTS   (BIT(31) - 1U)
/* TRM 10.5.7: wait 100 us between counter writes. */
#define WRITE_GAP_US 100U

struct wdt_fx3_data {
	uint32_t counts; /* installed timeout, in counts; 0 = none */
	uint8_t bits;    /* BITS1 for counts */
	bool enabled;
	bool odd;            /* the last counter write was counts - 1 */
	bool written;        /* last_write is valid */
	uint32_t last_write; /* k_cycle_get_32() at the last counter write */
};

static uint32_t clock_hz(void)
{
	uint32_t cs = sys_read32(WDT_CS);

	if ((cs & CS_BACKUP_CLK) != 0U) {
		return REF_CLOCK_HZ / (FIELD_GET(CS_BACKUP_DIVIDER_MASK, cs) + 1U);
	}

	return CLKIN_32_HZ;
}

/* Change MODE1/BITS1 without touching timer 0 or clearing its interrupt. */
static void cs_update(uint32_t mode, uint32_t bits)
{
	unsigned int key = irq_lock();
	uint32_t cs = sys_read32(WDT_CS) & ~(CS_INTR0 | CS_MODE1_MASK | CS_INTR1 | CS_BITS1_MASK);

	sys_write32(cs | CS_MODE1(mode) | CS_BITS1(bits), WDT_CS);
	irq_unlock(key);
}

static void counter_write(struct wdt_fx3_data *data, uint32_t value)
{
	if (data->written &&
	    k_cycle_get_32() - data->last_write < k_us_to_cyc_ceil32(WRITE_GAP_US)) {
		k_busy_wait(WRITE_GAP_US);
	}

	sys_write32(value, WDT_COUNTER);
	data->last_write = k_cycle_get_32();
	data->written = true;
}

/* Reload, alternating counts and counts - 1 so no value repeats. */
static void reload(struct wdt_fx3_data *data)
{
	data->odd = !data->odd;
	counter_write(data, data->odd ? data->counts - 1U : data->counts);
}

static int wdt_fx3_setup(const struct device *dev, uint8_t options)
{
	struct wdt_fx3_data *data = dev->data;

	if (data->enabled) {
		return -EBUSY;
	}

	if (data->counts == 0U) {
		return -EINVAL;
	}

	if ((options & (WDT_OPT_PAUSE_IN_SLEEP | WDT_OPT_PAUSE_HALTED_BY_DBG)) != 0U) {
		return -ENOTSUP;
	}

	/* Load the counter and let the write settle before reset mode is on. */
	reload(data);
	k_busy_wait(WRITE_GAP_US);
	cs_update(CS_MODE1_RESET, data->bits);
	data->enabled = true;

	return 0;
}

static int wdt_fx3_disable(const struct device *dev)
{
	struct wdt_fx3_data *data = dev->data;

	if (!data->enabled) {
		return -EFAULT;
	}

	cs_update(CS_MODE1_DISABLE, 0U);
	data->enabled = false;
	data->counts = 0U;

	return 0;
}

static int wdt_fx3_install_timeout(const struct device *dev, const struct wdt_timeout_cfg *cfg)
{
	struct wdt_fx3_data *data = dev->data;
	uint64_t counts;

	if (data->enabled) {
		return -EBUSY;
	}

	if (data->counts != 0U) {
		return -ENOMEM;
	}

	if (cfg->window.min != 0U || cfg->window.max == 0U) {
		return -EINVAL;
	}

	if (cfg->callback != NULL) {
		return -ENOTSUP;
	}

	if ((cfg->flags & WDT_FLAG_RESET_MASK) != WDT_FLAG_RESET_SOC) {
		return -ENOTSUP;
	}

	counts = DIV_ROUND_UP((uint64_t)cfg->window.max * clock_hz(), 1000U);
	if (counts < 2U || counts > MAX_COUNTS) {
		return -EINVAL;
	}

	data->counts = (uint32_t)counts;
	data->bits = (uint8_t)(32U - __builtin_clz(data->counts));

	return 0;
}

static int wdt_fx3_feed(const struct device *dev, int channel_id)
{
	struct wdt_fx3_data *data = dev->data;

	if (channel_id != 0 || data->counts == 0U) {
		return -EINVAL;
	}

	if (!data->enabled) {
		return -EINVAL;
	}

	reload(data);

	return 0;
}

static DEVICE_API(wdt, wdt_fx3_api) = {
	.setup = wdt_fx3_setup,
	.disable = wdt_fx3_disable,
	.install_timeout = wdt_fx3_install_timeout,
	.feed = wdt_fx3_feed,
};

static int wdt_fx3_init(const struct device *dev)
{
	ARG_UNUSED(dev);

	if (IS_ENABLED(CONFIG_WDT_DISABLE_AT_BOOT)) {
		cs_update(CS_MODE1_DISABLE, 0U);
	}

	return 0;
}

static struct wdt_fx3_data wdt_fx3_data_0;

DEVICE_DT_INST_DEFINE(0, wdt_fx3_init, NULL, &wdt_fx3_data_0, NULL, PRE_KERNEL_1,
		      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &wdt_fx3_api);
