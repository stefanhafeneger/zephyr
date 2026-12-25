/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon EZ-USB FX3 GPIF II, register mode.
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F):
 * - 10.6.1 PIB_CONFIG (block base): ENABLE[31] MMIO_ENABLE[30]
 *   PP_CFGMODE[29] PMMC_RESETN[27]; PIB_POWER (base + 0x7F04): RESETN[31]
 *   ACTIVE[0]. Bring-up order as in the FX3 SDK: PIB clock on, block
 *   powered, then configured.
 * - 10.7 GPIF registers at base + 0x4000; waveform memory: left entries at
 *   base + 0x5000 and right entries at base + 0x6000, 16 bytes per state,
 *   three words used (10.7.44/10.7.45).
 *
 * Waveform entries (10.7.44): NEXT[7:0] Fa-Fd[27:8] (5 bits each) f0[32:28]
 * f1[37:33] Alpha_Left[45:38] Alpha_Right[53:46] Beta[85:54]
 * REPEAT_COUNT[93:86] BETA_DEASSERT[94] VALID[95]. The entry stored at
 * state X describes the transition out of X to NEXT: it carries NEXT's
 * outputs and the functions evaluated while in NEXT; f0 true takes NEXT's
 * left entry, else f1 true its right entry. This reading of the format
 * matches the kit's SRAM example and was checked on hardware. The driver
 * builds the entries from a table of states, so the application describes
 * each state once.
 *
 * Measured on the CYUSB3KIT-003 and followed here: the firmware handshake
 * on the data registers uses GPIF_DATA_CTRL, whose valid bits are current;
 * the copies in GPIF_STATUS lag behind.
 */

#define DT_DRV_COMPAT infineon_fx3_gpif

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/misc/infineon_fx3_gpif/infineon_fx3_gpif.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(fx3_gpif, CONFIG_LOG_DEFAULT_LEVEL);

#define PIB_CONFIG(b)       ((b) + 0x0000U)
#define PIB_INTR(b)         ((b) + 0x0004U)
#define PIB_INTR_MASK(b)    ((b) + 0x0008U)
#define PIB_ERROR(b)        ((b) + 0x0020U)
#define PIB_POWER(b)        ((b) + 0x7F04U)
#define GPIF(b, off)        ((b) + 0x4000U + (off))
#define WAVE_LEFT(b, s, w)  ((b) + 0x5000U + 0x10U * (s) + 4U * (w))
#define WAVE_RIGHT(b, s, w) ((b) + 0x6000U + 0x10U * (s) + 4U * (w))

#define PIB_ENABLE        BIT(31)
#define PIB_MMIO_ENABLE   BIT(30)
#define PIB_PP_CFGMODE    BIT(29)
#define PIB_PMMC_RESETN   BIT(27)
#define PIB_ID_MASK       GENMASK(15, 0)
#define PIB_INTR_GPIF     BIT(4)  /* GPIF_INTR has a request; read-only */
#define PIB_INTR_GPIF_ERR BIT(31) /* write 1 to clear */
#define PIB_GPIF_ERR_CODE GENMASK(14, 10)
#define PIB_RESETN        BIT(31)
#define PIB_ACTIVE        BIT(0)

#define GPIF_CONFIG          0x000U
#define GPIF_BUS_CONFIG      0x004U
#define GPIF_BUS_CONFIG2     0x008U
#define GPIF_AD_CONFIG       0x00CU
#define GPIF_STATUS          0x010U
#define GPIF_INTR            0x014U
#define GPIF_INTR_MASK       0x018U
#define GPIF_CTRL_BUS_DIR    0x024U
#define GPIF_CTRL_BUS_DEF    0x028U
#define GPIF_CTRL_BUS_POL    0x02CU
#define GPIF_CTRL_BUS_TOGGLE 0x030U
#define GPIF_CTRL_BUS_SEL(n) (0x034U + 4U * (n))
#define GPIF_CTRL_COUNT_CFG  0x074U /* then RESET, LIMIT */
#define GPIF_ADDR_COUNT_CFG  0x080U /* then RESET, LIMIT */
#define GPIF_STATE_COUNT_CFG 0x08CU /* then LIMIT */
#define GPIF_DATA_COUNT_CFG  0x094U /* then RESET, LIMIT */
#define GPIF_CTRL_COMP_VALUE 0x0A0U /* then MASK, DATA and ADDR pairs */
#define GPIF_DATA_CTRL       0x0B8U
#define GPIF_INGRESS_DATA(t) (0x0BCU + 4U * (t))
#define GPIF_EGRESS_DATA(t)  (0x0CCU + 4U * (t))
#define GPIF_THREAD_CFG(t)   (0x0FCU + 4U * (t))
#define GPIF_WAVEFORM_CTRL   0x118U
#define GPIF_WAVEFORM_SWITCH 0x11CU
#define GPIF_BETA_DEASSERT   0x12CU
#define GPIF_FUNCTION(n)     (0x130U + 4U * (n))

#define STATUS_INTR_STATE GENMASK(31, 24)
#define GPIF_EVENTS       (GENMASK(23, 16) | GENMASK(10, 0))

#define GPIF_CFG_ENABLE         BIT(31)
#define GPIF_CFG_CLK_SOURCE_INT BIT(4)

#define DATA_CTRL_IN(t) BIT(t)        /* write 1: clear IN_DATA_VALID[t] */
#define DATA_CTRL_EG(t) BIT(4U + (t)) /* write 1: set EG_DATA_VALID[t] */

#define WCTRL_VALID      BIT(0)
#define WCTRL_PAUSE      BIT(1)
#define WCTRL_STAT       GENMASK(10, 8)
#define WCTRL_CPU_LAMBDA BIT(11)
#define WCTRL_ALPHA_INIT GENMASK(23, 16)
#define WCTRL_STATE      GENMASK(31, 24)

#define SWITCH_GO   BIT(0)
#define SWITCH_NOW  BIT(2)
#define SWITCH_DEST GENMASK(23, 16)

#define POWER_TIMEOUT_US 1000U
/* Rate the PIB clock runs at before an interface sets its own. */
#define PIB_DEFAULT_HZ   MHZ(100)

struct fx3_gpif_dev_config {
	uintptr_t base;
	void (*irq_config)(void);
	const struct pinctrl_dev_config *pcfg;
	const struct device *clk;
	clock_control_subsys_t clk_id;
};

struct fx3_gpif_data {
	struct k_mutex lock;
	bool loaded;
	fx3_gpif_callback_t cb;
	void *user_data;
	/* Other PIB_INTR sources and their handler (fx3_gpif_set_pib_handler) */
	uint32_t pib_mask;
	fx3_gpif_pib_handler_t pib_handler;
	void *pib_user_data;
};

static inline uintptr_t gpif_reg(const struct device *dev, uint32_t off)
{
	const struct fx3_gpif_dev_config *cfg = dev->config;

	return GPIF(cfg->base, off);
}

/* Index of truth table @p tt in @p fns, added if new; -ENOSPC when full. */
static int function_index(uint16_t *fns, uint8_t *nfns, uint16_t tt)
{
	for (uint8_t i = 0U; i < *nfns; i++) {
		if (fns[i] == tt) {
			return i;
		}
	}
	if (*nfns == FX3_GPIF_MAX_FUNCTIONS) {
		return -ENOSPC;
	}
	fns[*nfns] = tt;
	return (*nfns)++;
}

/* Waveform entry for the transition into state @p to (see the top). */
static int build_entry(const struct fx3_gpif_config *gc, uint8_t to, uint16_t *fns, uint8_t *nfns,
		       uint32_t w[3])
{
	const struct fx3_gpif_state *n = &gc->states[to];
	int f0 = function_index(fns, nfns, n->left_fn);
	int f1 = function_index(fns, nfns, n->right_fn);
	uint64_t lo = to;

	if (f0 < 0 || f1 < 0) {
		return -ENOSPC;
	}
	for (int i = 0; i < 4; i++) {
		lo |= (uint64_t)(n->lambda[i] & 0x1FU) << (8 + 5 * i);
	}
	lo |= (uint64_t)f0 << 28;
	lo |= (uint64_t)f1 << 33;
	lo |= (uint64_t)n->alpha << 38;
	lo |= (uint64_t)n->alpha << 46;
	lo |= (uint64_t)(n->beta & 0x3FFU) << 54;

	w[0] = (uint32_t)lo;
	w[1] = (uint32_t)(lo >> 32);
	w[2] = (n->beta >> 10) | ((uint32_t)n->repeat << 22) | (n->beta_once ? BIT(30) : 0U) |
	       BIT(31);
	return 0;
}

static bool next_ok(const struct fx3_gpif_config *gc, uint8_t s)
{
	return s < gc->num_states;
}

static void write_entry(uintptr_t addr0, const uint32_t w[3])
{
	for (int i = 0; i < 3; i++) {
		sys_write32(w[i], addr0 + 4U * i);
	}
}

static int load_waveforms(const struct device *dev, const struct fx3_gpif_config *gc)
{
	const struct fx3_gpif_dev_config *cfg = dev->config;
	uint16_t fns[FX3_GPIF_MAX_FUNCTIONS];
	uint8_t nfns = 0U;
	uint32_t w[3];
	int ret;

	for (uint16_t s = 0U; s < FX3_GPIF_MAX_STATES; s++) {
		for (int i = 0; i < 3; i++) {
			sys_write32(0U, WAVE_LEFT(cfg->base, s, i));
			sys_write32(0U, WAVE_RIGHT(cfg->base, s, i));
		}
	}
	for (uint16_t s = 0U; s < gc->num_states; s++) {
		const struct fx3_gpif_state *st = &gc->states[s];

		ret = build_entry(gc, st->left, fns, &nfns, w);
		if (ret != 0) {
			return ret;
		}
		write_entry(WAVE_LEFT(cfg->base, s, 0), w);
		if (st->right_fn != FX3_GPIF_FN_FALSE) {
			ret = build_entry(gc, st->right, fns, &nfns, w);
			if (ret != 0) {
				return ret;
			}
			write_entry(WAVE_RIGHT(cfg->base, s, 0), w);
		}
	}
	for (uint8_t f = 0U; f < FX3_GPIF_MAX_FUNCTIONS; f++) {
		sys_write32(f < nfns ? fns[f] : 0U, gpif_reg(dev, GPIF_FUNCTION(f)));
	}
	return 0;
}

static void write_regs(const struct device *dev, const struct fx3_gpif_config *gc)
{
	static const uint32_t counters[] = {GPIF_CTRL_COUNT_CFG, GPIF_ADDR_COUNT_CFG,
					    GPIF_DATA_COUNT_CFG};
	const uint32_t count_vals[][3] = {
		{gc->ctrl_count_config, gc->ctrl_count_reset, gc->ctrl_count_limit},
		{gc->addr_count_config, gc->addr_count_reset, gc->addr_count_limit},
		{gc->data_count_config, gc->data_count_reset, gc->data_count_limit},
	};
	const uint32_t comps[] = {gc->ctrl_comp_value, gc->ctrl_comp_mask,  gc->data_comp_value,
				  gc->data_comp_mask,  gc->addr_comp_value, gc->addr_comp_mask};

	sys_write32(gc->bus_config, gpif_reg(dev, GPIF_BUS_CONFIG));
	sys_write32(gc->bus_config2, gpif_reg(dev, GPIF_BUS_CONFIG2));
	sys_write32(gc->ad_config, gpif_reg(dev, GPIF_AD_CONFIG));
	sys_write32(gc->ctrl_bus_direction, gpif_reg(dev, GPIF_CTRL_BUS_DIR));
	sys_write32(gc->ctrl_bus_default, gpif_reg(dev, GPIF_CTRL_BUS_DEF));
	sys_write32(gc->ctrl_bus_polarity, gpif_reg(dev, GPIF_CTRL_BUS_POL));
	sys_write32(gc->ctrl_bus_toggle, gpif_reg(dev, GPIF_CTRL_BUS_TOGGLE));
	for (int n = 0; n < 16; n++) {
		sys_write32(gc->ctrl_bus_select[n], gpif_reg(dev, GPIF_CTRL_BUS_SEL(n)));
	}
	for (int c = 0; c < ARRAY_SIZE(counters); c++) {
		for (int i = 0; i < 3; i++) {
			sys_write32(count_vals[c][i], gpif_reg(dev, counters[c] + 4U * i));
		}
	}
	sys_write32(gc->state_count_config, gpif_reg(dev, GPIF_STATE_COUNT_CFG));
	sys_write32(gc->state_count_limit, gpif_reg(dev, GPIF_STATE_COUNT_CFG + 4U));
	for (int i = 0; i < ARRAY_SIZE(comps); i++) {
		sys_write32(comps[i], gpif_reg(dev, GPIF_CTRL_COMP_VALUE + 4U * i));
	}
	for (int t = 0; t < FX3_GPIF_NUM_THREADS; t++) {
		sys_write32(gc->thread_config[t], gpif_reg(dev, GPIF_THREAD_CFG(t)));
	}
	sys_write32(gc->beta_once_mask, gpif_reg(dev, GPIF_BETA_DEASSERT));
}

/* Poll until (reg & bit) is @p set, or the timeout passes. */
static int wait_bit(uintptr_t reg, uint32_t bit, bool set, k_timeout_t timeout)
{
	k_timepoint_t end = sys_timepoint_calc(timeout);

	while (((sys_read32(reg) & bit) != 0U) != set) {
		if (sys_timepoint_expired(end)) {
			return ((sys_read32(reg) & bit) != 0U) == set ? 0 : -EAGAIN;
		}
		k_busy_wait(1);
	}
	return 0;
}

static void stop_locked(const struct device *dev)
{
	struct fx3_gpif_data *data = dev->data;

	/*
	 * Pause the machine and invalidate the waveform while the block is
	 * still enabled, and release the pause only once GPIF_STAT shows the
	 * waveform invalid: otherwise the next load resumes the old state.
	 */
	sys_set_bits(gpif_reg(dev, GPIF_WAVEFORM_CTRL), WCTRL_PAUSE);
	k_busy_wait(10);
	sys_write32(WCTRL_PAUSE, gpif_reg(dev, GPIF_WAVEFORM_CTRL));
	(void)wait_bit(gpif_reg(dev, GPIF_WAVEFORM_CTRL), WCTRL_STAT, false, K_USEC(100));
	sys_write32(0U, gpif_reg(dev, GPIF_WAVEFORM_CTRL));
	sys_write32(0U, gpif_reg(dev, GPIF_WAVEFORM_SWITCH));
	sys_write32(0U, gpif_reg(dev, GPIF_CONFIG));
	data->loaded = false;
}

int fx3_gpif_load(const struct device *dev, const struct fx3_gpif_config *gc)
{
	const struct fx3_gpif_dev_config *cfg = dev->config;
	struct fx3_gpif_data *data = dev->data;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	stop_locked(dev);

	if (gc->num_states == 0U || gc->num_states > FX3_GPIF_MAX_STATES) {
		ret = -EINVAL;
		goto out;
	}
	for (uint16_t s = 0U; s < gc->num_states; s++) {
		const struct fx3_gpif_state *st = &gc->states[s];

		if (!next_ok(gc, st->left) ||
		    (st->right_fn != FX3_GPIF_FN_FALSE && !next_ok(gc, st->right))) {
			ret = -EINVAL;
			goto out;
		}
	}
	if (gc->clock_hz != 0U) {
		ret = clock_control_set_rate(cfg->clk, cfg->clk_id,
					     (clock_control_subsys_rate_t)gc->clock_hz);
		if (ret != 0) {
			goto out;
		}
	}
	ret = load_waveforms(dev, gc);
	if (ret != 0) {
		/* Leave no partial table behind. */
		stop_locked(dev);
		goto out;
	}
	write_regs(dev, gc);
	sys_write32((gc->config & ~(GPIF_CFG_ENABLE | GPIF_CFG_CLK_SOURCE_INT)) |
			    (gc->clock_hz != 0U ? GPIF_CFG_CLK_SOURCE_INT : 0U) | GPIF_CFG_ENABLE,
		    gpif_reg(dev, GPIF_CONFIG));
	/* Arm the waveforms; the machine waits for a switch. */
	sys_write32(FIELD_PREP(WCTRL_ALPHA_INIT, gc->alpha_init) | WCTRL_VALID,
		    gpif_reg(dev, GPIF_WAVEFORM_CTRL));
	data->loaded = true;
out:
	k_mutex_unlock(&data->lock);
	return ret;
}

int fx3_gpif_switch(const struct device *dev, uint8_t state)
{
	struct fx3_gpif_data *data = dev->data;

	if (!data->loaded) {
		return -EIO;
	}
	sys_write32(FIELD_PREP(SWITCH_DEST, state) | SWITCH_NOW | SWITCH_GO,
		    gpif_reg(dev, GPIF_WAVEFORM_SWITCH));
	return 0;
}

int fx3_gpif_stop(const struct device *dev)
{
	struct fx3_gpif_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	stop_locked(dev);
	k_mutex_unlock(&data->lock);
	return 0;
}

uint8_t fx3_gpif_get_state(const struct device *dev)
{
	return FIELD_GET(WCTRL_STATE, sys_read32(gpif_reg(dev, GPIF_WAVEFORM_CTRL)));
}

int fx3_gpif_wait_state(const struct device *dev, uint8_t state, k_timeout_t timeout)
{
	k_timepoint_t end = sys_timepoint_calc(timeout);

	while (fx3_gpif_get_state(dev) != state) {
		if (sys_timepoint_expired(end)) {
			return fx3_gpif_get_state(dev) == state ? 0 : -EAGAIN;
		}
		k_busy_wait(1);
	}
	return 0;
}

int fx3_gpif_set_callback(const struct device *dev, uint32_t events, fx3_gpif_callback_t cb,
			  void *user_data)
{
	const struct fx3_gpif_dev_config *cfg = dev->config;
	struct fx3_gpif_data *data = dev->data;
	uint32_t mask = cb != NULL ? (events & GPIF_EVENTS) : 0U;

	if ((events & ~(GPIF_EVENTS | FX3_GPIF_EVT_ERROR)) != 0U) {
		return -EINVAL;
	}

	unsigned int key = irq_lock();

	sys_write32(0U, gpif_reg(dev, GPIF_INTR_MASK));
	data->cb = cb;
	data->user_data = user_data;
	/* Drop requests from before: only new events are reported. */
	sys_write32(GPIF_EVENTS, gpif_reg(dev, GPIF_INTR));
	sys_write32(mask, gpif_reg(dev, GPIF_INTR_MASK));
	sys_write32((cb != NULL ? (PIB_INTR_GPIF | PIB_INTR_GPIF_ERR) : 0U) | data->pib_mask,
		    PIB_INTR_MASK(cfg->base));
	irq_unlock(key);
	return 0;
}

int fx3_gpif_set_pib_handler(const struct device *dev, uint32_t mask,
			     fx3_gpif_pib_handler_t handler, void *user_data)
{
	const struct fx3_gpif_dev_config *cfg = dev->config;
	struct fx3_gpif_data *data = dev->data;
	const uint32_t other = FX3_GPIF_PIB_INTR_RD_MB_EMPTY | FX3_GPIF_PIB_INTR_WR_MB_FULL;

	if ((mask & ~other) != 0U || (mask != 0U && handler == NULL)) {
		return -EINVAL;
	}

	unsigned int key = irq_lock();

	data->pib_mask = mask;
	data->pib_handler = handler;
	data->pib_user_data = user_data;
	sys_write32((sys_read32(PIB_INTR_MASK(cfg->base)) & ~other) | mask,
		    PIB_INTR_MASK(cfg->base));
	irq_unlock(key);
	return 0;
}

static void fx3_gpif_isr(const struct device *dev)
{
	const struct fx3_gpif_dev_config *cfg = dev->config;
	struct fx3_gpif_data *data = dev->data;
	uint32_t pib = sys_read32(PIB_INTR(cfg->base)) & sys_read32(PIB_INTR_MASK(cfg->base));
	uint32_t ev = 0U;
	uint8_t err = 0U;

	if ((pib & PIB_INTR_GPIF) != 0U) {
		ev = sys_read32(gpif_reg(dev, GPIF_INTR)) &
		     sys_read32(gpif_reg(dev, GPIF_INTR_MASK));
		sys_write32(ev, gpif_reg(dev, GPIF_INTR));
	}
	if ((pib & PIB_INTR_GPIF_ERR) != 0U) {
		err = FIELD_GET(PIB_GPIF_ERR_CODE, sys_read32(PIB_ERROR(cfg->base)));
		sys_write32(PIB_INTR_GPIF_ERR, PIB_INTR(cfg->base));
		ev |= FX3_GPIF_EVT_ERROR;
	}
	if (ev != 0U && data->cb != NULL) {
		uint8_t state =
			FIELD_GET(STATUS_INTR_STATE, sys_read32(gpif_reg(dev, GPIF_STATUS)));

		data->cb(dev, ev, state, err, data->user_data);
	}
	if ((pib & data->pib_mask) != 0U && data->pib_handler != NULL) {
		data->pib_handler(dev, pib & data->pib_mask, data->pib_user_data);
	}
}

void fx3_gpif_set_cpu_lambda(const struct device *dev, bool value)
{
	struct fx3_gpif_data *data = dev->data;
	uintptr_t reg = gpif_reg(dev, GPIF_WAVEFORM_CTRL);

	k_mutex_lock(&data->lock, K_FOREVER);
	if (value) {
		sys_write32(sys_read32(reg) | WCTRL_CPU_LAMBDA, reg);
	} else {
		sys_write32(sys_read32(reg) & ~WCTRL_CPU_LAMBDA, reg);
	}
	k_mutex_unlock(&data->lock);
}

int fx3_gpif_write_word(const struct device *dev, uint8_t thread, uint32_t word,
			k_timeout_t timeout)
{
	uintptr_t ctrl = gpif_reg(dev, GPIF_DATA_CTRL);
	int ret;

	if (thread >= FX3_GPIF_NUM_THREADS) {
		return -EINVAL;
	}
	ret = wait_bit(ctrl, DATA_CTRL_EG(thread), false, timeout);
	if (ret != 0) {
		return ret;
	}
	sys_write32(word, gpif_reg(dev, GPIF_EGRESS_DATA(thread)));
	sys_write32(DATA_CTRL_EG(thread), ctrl);
	return 0;
}

int fx3_gpif_wait_egress(const struct device *dev, uint8_t thread, k_timeout_t timeout)
{
	if (thread >= FX3_GPIF_NUM_THREADS) {
		return -EINVAL;
	}
	return wait_bit(gpif_reg(dev, GPIF_DATA_CTRL), DATA_CTRL_EG(thread), false, timeout);
}

int fx3_gpif_read_word(const struct device *dev, uint8_t thread, uint32_t *word,
		       k_timeout_t timeout)
{
	uintptr_t ctrl = gpif_reg(dev, GPIF_DATA_CTRL);
	int ret;

	if (thread >= FX3_GPIF_NUM_THREADS) {
		return -EINVAL;
	}
	ret = wait_bit(ctrl, DATA_CTRL_IN(thread), true, timeout);
	if (ret != 0) {
		return ret;
	}
	*word = sys_read32(gpif_reg(dev, GPIF_INGRESS_DATA(thread)));
	sys_write32(DATA_CTRL_IN(thread), ctrl);
	return 0;
}

void fx3_gpif_flush_ingress(const struct device *dev, uint8_t thread)
{
	/*
	 * A stopped read machine may still deliver words it had fetched; on
	 * the kit up to two followed one another, so clear a few times.
	 */
	for (int i = 0; i < 8 && thread < FX3_GPIF_NUM_THREADS; i++) {
		sys_write32(DATA_CTRL_IN(thread), gpif_reg(dev, GPIF_DATA_CTRL));
		k_busy_wait(20);
	}
}

static int fx3_gpif_init(const struct device *dev)
{
	const struct fx3_gpif_dev_config *cfg = dev->config;
	struct fx3_gpif_data *data = dev->data;
	int ret;

	k_mutex_init(&data->lock);

	ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret != 0) {
		return ret;
	}
	if (!device_is_ready(cfg->clk)) {
		return -ENODEV;
	}
	ret = clock_control_set_rate(cfg->clk, cfg->clk_id,
				     (clock_control_subsys_rate_t)PIB_DEFAULT_HZ);
	if (ret == 0) {
		ret = clock_control_on(cfg->clk, cfg->clk_id);
	}
	if (ret != 0) {
		return ret;
	}

	sys_write32(PIB_RESETN, PIB_POWER(cfg->base));
	if (!WAIT_FOR((sys_read32(PIB_POWER(cfg->base)) & PIB_ACTIVE) != 0U, POWER_TIMEOUT_US,
		      k_busy_wait(1))) {
		LOG_ERR("PIB block does not power up");
		return -EIO;
	}

	uint32_t id = sys_read32(PIB_CONFIG(cfg->base)) & PIB_ID_MASK;
	uint32_t on = id | PIB_PMMC_RESETN | PIB_MMIO_ENABLE | PIB_ENABLE;

	sys_write32(on | PIB_PP_CFGMODE, PIB_CONFIG(cfg->base));
	sys_write32(0xFFFFFFFFU, gpif_reg(dev, GPIF_INTR));
	sys_write32(0U, gpif_reg(dev, GPIF_INTR_MASK));
	sys_write32(on, PIB_CONFIG(cfg->base));

	sys_write32(0U, PIB_INTR_MASK(cfg->base));
	sys_write32(PIB_INTR_GPIF_ERR, PIB_INTR(cfg->base));
	cfg->irq_config();
	return 0;
}

/* VIC source 7 (GPIF_CORE), the second interrupt: PIB_INTR. */
#define FX3_GPIF_INIT(n)                                                                           \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	static void fx3_gpif_irq_config_##n(void)                                                  \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQ_BY_IDX(n, 1, irq), DT_INST_IRQ_BY_IDX(n, 1, priority),     \
			    fx3_gpif_isr, DEVICE_DT_INST_GET(n), 0);                               \
		irq_enable(DT_INST_IRQ_BY_IDX(n, 1, irq));                                         \
	}                                                                                          \
	static const struct fx3_gpif_dev_config fx3_gpif_cfg_##n = {                               \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.irq_config = fx3_gpif_irq_config_##n,                                             \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.clk = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                      \
		.clk_id = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, id),                      \
	};                                                                                         \
	static struct fx3_gpif_data fx3_gpif_data_##n;                                             \
	DEVICE_DT_INST_DEFINE(n, fx3_gpif_init, NULL, &fx3_gpif_data_##n, &fx3_gpif_cfg_##n,       \
			      POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE, NULL);

DT_INST_FOREACH_STATUS_OKAY(FX3_GPIF_INIT)
