/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon EZ-USB FX3 I2S transmitter, interrupt-driven (register mode, no DMA).
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F):
 * - 8.8: the FX3 is an I2S controller and transmitter only. 8-, 16-, 24- and
 *   32-bit samples; I2S, left- and right-justified formats; mono sends the
 *   left sample on both channels. With FIXED_SCK = 0, SCK = 2 x bits x WS,
 *   which 24-bit samples do not support (8.8.4.6), so they use FIXED_SCK
 *   (SCK = 64 x WS, samples padded to 32 bits).
 * - 10.18.1 I2S_CONFIG: ENABLE[31] (set only after the rest is configured;
 *   clearing it with DMA_MODE = 0 loses no samples: they stay in the FIFO),
 *   TX_CLEAR[30] (only with ENABLE = 0, then wait for TX*_DONE), MODE[12:11],
 *   BIT_WIDTH[10:8],
 *   DMA_MODE[6], MONO[5], FIXED_SCK[4], WSMODE[3], ENDIAN[2].
 * - 10.18.2-4 I2S_STATUS, I2S_INTR, I2S_INTR_MASK: BUSY[28], ERROR_CODE
 *   [27:24], ERROR[8] (sticky, write 1 to clear; codes 11/12 are left/right
 *   FIFO underflow),
 *   TXR_HALF/SPACE/DONE[5:3], TXL_HALF/SPACE/DONE[2:0]. TX*_DONE asserts
 *   only with ENABLE = 0, once the FIFO and shift register are empty. INTR
 *   bits latch on the rising edge of the STATUS bits.
 * - 10.18.5/6 I2S_EGRESS_DATA_LEFT/RIGHT: one sample per write, LSB justified.
 * - 10.18.10 I2S_POWER: RESETN[31], ACTIVE[0].
 * The I2S core clock is 4x the bit clock (SDK CyU3PI2sSetConfig), and
 * transmission starts only when both FIFOs hold data (8.8.3).
 *
 * The ISR refills both FIFOs whenever the left FIFO is at least half empty.
 * Running out of queued blocks while RUNNING underflows the FIFO: the block
 * reports ERROR and the driver goes to the ERROR state. To stop, the driver
 * queues the last sample and leaves the block enabled: the underflow that
 * follows once the FIFO has run dry marks the end, and only then is ENABLE
 * cleared (clearing it earlier would keep the FIFO's samples unsent).
 *
 * The core clock, which is also I2S_MCLK (measured: MCLK = core clock, so
 * 128 x WS for 16-bit samples; with an external MCLK, i2s-mclk-frequency on
 * the clock controller, it is that clock, and only the frame rate it gives
 * is accepted), runs only while
 * the block works: from START
 * until the stream has ended, and briefly in init, configure and
 * DROP/PREPARE, where the block must go idle. Clearing ERROR takes effect
 * only while it runs (seen on hardware), so that is done before gating it.
 */

#define DT_DRV_COMPAT infineon_fx3_i2s

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/i2s.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(i2s_infineon_fx3, CONFIG_I2S_LOG_LEVEL);

#define FX3_I2S_CONFIG       0x000U
#define FX3_I2S_STATUS       0x004U
#define FX3_I2S_INTR         0x008U
#define FX3_I2S_INTR_MASK    0x00CU
#define FX3_I2S_EGRESS_LEFT  0x010U
#define FX3_I2S_EGRESS_RIGHT 0x014U
/*
 * I2S_SOCKET: LEFT_SOCKET[7:0], RIGHT_SOCKET[15:8]; both 0 after reset, which
 * makes the block read both channels, interleaved, from the left socket. TRM
 * 10.18.8 gives its address as 0xE0000304, which holds nothing on hardware;
 * it is at offset 0x1C (as in the SDK's i2s_regs.h), and takes writes only
 * while the core clock runs.
 */
#define FX3_I2S_SOCKET       0x01CU
#define FX3_I2S_POWER        0x3F4U

#define CFG_ENABLE       BIT(31)
#define CFG_TX_CLEAR     BIT(30)
#define CFG_MODE_MASK    GENMASK(12, 11)
#define CFG_MODE(m)      FIELD_PREP(CFG_MODE_MASK, (m))
#define CFG_MODE_I2S     0U
#define CFG_MODE_LEFT    1U
#define CFG_MODE_RIGHT   2U
#define CFG_BIT_WIDTH(w) FIELD_PREP(GENMASK(10, 8), (w))
#define CFG_DMA_MODE     BIT(6)
#define CFG_MONO         BIT(5)
#define CFG_FIXED_SCK    BIT(4)
#define CFG_ENDIAN_LSB   BIT(2)

#define ST_BUSY             BIT(28)
#define ST_ERROR_CODE       GENMASK(27, 24)
#define ERR_UNDERFLOW_LEFT  11U
#define ERR_UNDERFLOW_RIGHT 12U
#define ST_ERROR            BIT(8)
#define ST_TXR_SPACE        BIT(4)
#define ST_TXR_DONE         BIT(3)
#define ST_TXL_HALF         BIT(2)
#define ST_TXL_SPACE        BIT(1)
#define ST_TXL_DONE         BIT(0)

#define POWER_RESETN BIT(31)
#define POWER_ACTIVE BIT(0)

/* Core clock per bit clock (SDK CyU3PI2sSetConfig). */
#define CORE_PER_SCK 4U
/* Longest wait for the block to go idle or finish a stop, in ms. */
#define IDLE_WAIT_MS 100U

/* Blocks handed to the DMA driver at a time (at most its ring size). */
#define DMA_INFLIGHT 8U

struct i2s_fx3_config {
	uintptr_t base;
	const struct device *dma_dev; /* NULL: interrupt-driven register mode */
	uint32_t dma_ch[2];           /* left, right socket */
	const struct pinctrl_dev_config *pcfg;
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
	void (*irq_config)(void);
};

struct tx_item {
	void *mem;
	size_t size;
};

struct i2s_fx3_data {
	enum i2s_state state;
	struct i2s_config cfg;
	struct k_msgq queue;
	struct tx_item items[CONFIG_I2S_INFINEON_FX3_TX_BLOCK_COUNT];
	uint32_t hw_config;   /* I2S_CONFIG without ENABLE */
	uint8_t sample_bytes; /* bytes per sample in a block: 1, 2 or 4 */
	struct tx_item cur;   /* block being sent; cur.mem == NULL: none */
	size_t off;           /* bytes of cur already in the FIFO */
	bool drain;           /* STOPPING: send the whole queue (else only cur) */
	bool last_queued;     /* STOPPING: all samples are in the FIFO */
	/* DMA mode */
	const struct device *dev;
	struct tx_item fly[DMA_INFLIGHT]; /* blocks with the DMA driver, oldest first */
	uint8_t fly_head;
	uint8_t fly_count;
	uint8_t fly_max;
	uint8_t done[2];      /* halves sent, per channel, not yet retired */
	uint8_t stop_left[2]; /* STOP: halves still to send, per channel */
	struct k_spinlock scratch_lock;
	uint8_t scratch[CONFIG_I2S_INFINEON_FX3_DMA_SCRATCH_SIZE] __aligned(4);
};

/*
 * I2S_CONFIG while stopped: without DMA_MODE, since with it set the block
 * stays BUSY after a stream ends (seen on hardware); START sets it again,
 * in a write of its own before ENABLE.
 */
static inline uint32_t idle_config(const struct i2s_fx3_data *data)
{
	return data->hw_config & ~CFG_DMA_MODE;
}

static inline bool use_dma(const struct device *dev)
{
	const struct i2s_fx3_config *cfg = dev->config;

	return cfg->dma_dev != NULL;
}

static inline uint32_t rd(const struct device *dev, uint32_t off)
{
	const struct i2s_fx3_config *cfg = dev->config;

	return sys_read32(cfg->base + off);
}

static inline void wr(const struct device *dev, uint32_t off, uint32_t val)
{
	const struct i2s_fx3_config *cfg = dev->config;

	sys_write32(val, cfg->base + off);
}

static int wait_status(const struct device *dev, uint32_t mask, uint32_t want)
{
	int64_t end = k_uptime_get() + IDLE_WAIT_MS;

	while ((rd(dev, FX3_I2S_STATUS) & mask) != want) {
		if (k_uptime_get() > end) {
			return -ETIMEDOUT;
		}
		k_busy_wait(10);
	}
	return 0;
}

static uint32_t sample_at(const struct i2s_fx3_data *data, size_t off)
{
	const uint8_t *p = (const uint8_t *)data->cur.mem + off;

	switch (data->sample_bytes) {
	case 1:
		return *p;
	case 2:
		return *(const uint16_t *)p;
	default:
		return *(const uint32_t *)p;
	}
}

static void free_cur(struct i2s_fx3_data *data)
{
	if (data->cur.mem != NULL) {
		k_mem_slab_free(data->cfg.mem_slab, data->cur.mem);
		data->cur.mem = NULL;
	}
}

static void flush_queue(struct i2s_fx3_data *data)
{
	struct tx_item item;

	free_cur(data);
	while (k_msgq_get(&data->queue, &item, K_NO_WAIT) == 0) {
		k_mem_slab_free(data->cfg.mem_slab, item.mem);
	}
}

/* Move queued samples into the FIFOs. Called with interrupts locked. */
static void fill(const struct device *dev)
{
	struct i2s_fx3_data *data = dev->data;
	bool stereo = data->cfg.channels == 2U;
	uint32_t need = stereo ? (ST_TXL_SPACE | ST_TXR_SPACE) : ST_TXL_SPACE;
	size_t frame = data->sample_bytes * data->cfg.channels;

	while (!data->last_queued) {
		if (data->cur.mem == NULL) {
			if (data->state == I2S_STATE_STOPPING &&
			    (!data->drain || k_msgq_num_used_get(&data->queue) == 0U)) {
				/* The underflow once the FIFO runs dry ends the stop. */
				data->last_queued = true;
				return;
			}
			if (k_msgq_get(&data->queue, &data->cur, K_NO_WAIT) != 0) {
				return; /* nothing queued: an underflow will follow */
			}
			data->off = 0U;
		}

		if ((rd(dev, FX3_I2S_STATUS) & need) != need) {
			return;
		}

		wr(dev, FX3_I2S_EGRESS_LEFT, sample_at(data, data->off));
		if (stereo) {
			wr(dev, FX3_I2S_EGRESS_RIGHT,
			   sample_at(data, data->off + data->sample_bytes));
		}
		data->off += frame;
		if (data->off + frame > data->cur.size) {
			free_cur(data);
		}
	}
}

/*
 * DMA mode. The left and right sockets each take their channel's samples
 * byte-packed (TRM 8.8), so a stereo block is reordered in place into its
 * left half followed by its right half, and the halves are queued on the
 * two channels; 24-bit samples are packed to 3 bytes at the same time. A
 * block is retired once both halves are sent. STOP stops each socket once
 * its half of the block being sent is out, so the blocks queued behind it
 * are not sent. As in register
 * mode, the block reports a FIFO underflow (ERROR code 11/12) when the data
 * runs out, although TRM 8.8.4.4 describes that case as a mute with NO_DATA;
 * while stopping, that underflow marks the end.
 */
/* Bytes per sample on the DMA sockets: byte-packed (TRM 8.8.3). */
static inline size_t dma_sample_bytes(const struct i2s_fx3_data *data)
{
	return data->cfg.word_size == 24U ? 3U : data->sample_bytes;
}

/* Whether a block must be rewritten for the sockets: stereo or 24-bit. */
static inline bool needs_split(const struct i2s_fx3_data *data)
{
	return data->cfg.channels == 2U || dma_sample_bytes(data) != data->sample_bytes;
}

/*
 * Rewrite @p mem in place as each channel's samples in a row, at the socket
 * sample size (little-endian, so the low bytes of a 24-bit sample are kept).
 * Returns the new size.
 */
static int split_block(struct i2s_fx3_data *data, uint8_t *mem, size_t size)
{
	size_t sb = data->sample_bytes;
	size_t psb = dma_sample_bytes(data);
	size_t ch = data->cfg.channels;
	size_t n = size / (ch * sb);

	if (size > sizeof(data->scratch)) {
		return -EINVAL;
	}

	k_spinlock_key_t key = k_spin_lock(&data->scratch_lock);

	memcpy(data->scratch, mem, size);
	for (size_t i = 0; i < n; i++) {
		for (size_t c = 0; c < ch; c++) {
			memcpy(mem + (c * n + i) * psb, data->scratch + (i * ch + c) * sb, psb);
		}
	}
	k_spin_unlock(&data->scratch_lock, key);
	return (int)(n * ch * psb);
}

static size_t half_size(const struct i2s_fx3_data *data, size_t size)
{
	return data->cfg.channels == 2U ? size / 2U : size;
}

/* Hand one block to the DMA driver. Called with interrupts locked. */
static int dma_push(const struct device *dev, const struct tx_item *item)
{
	const struct i2s_fx3_config *cfg = dev->config;
	struct i2s_fx3_data *data = dev->data;
	size_t half = half_size(data, item->size);
	int ret = dma_reload(cfg->dma_dev, cfg->dma_ch[0], (uint32_t)item->mem, 0U, half);

	if (ret == 0 && data->cfg.channels == 2U) {
		ret = dma_reload(cfg->dma_dev, cfg->dma_ch[1], (uint32_t)item->mem + half, 0U,
				 half);
	}
	if (ret == 0) {
		data->fly[(data->fly_head + data->fly_count) % DMA_INFLIGHT] = *item;
		data->fly_count++;
	}
	return ret;
}

/* Move queued blocks to the DMA driver while it has room. IRQs locked. */
static void dma_refill(const struct device *dev)
{
	struct i2s_fx3_data *data = dev->data;
	struct tx_item item;

	while (data->fly_count < data->fly_max && k_msgq_peek(&data->queue, &item) == 0) {
		if (dma_push(dev, &item) != 0) {
			break;
		}
		(void)k_msgq_get(&data->queue, &item, K_NO_WAIT);
	}
}

static void dma_flush(const struct device *dev)
{
	const struct i2s_fx3_config *cfg = dev->config;
	struct i2s_fx3_data *data = dev->data;

	(void)dma_stop(cfg->dma_dev, cfg->dma_ch[0]);
	if (data->cfg.channels == 2U) {
		(void)dma_stop(cfg->dma_dev, cfg->dma_ch[1]);
	}
	while (data->fly_count > 0U) {
		k_mem_slab_free(data->cfg.mem_slab, data->fly[data->fly_head].mem);
		data->fly_head = (data->fly_head + 1U) % DMA_INFLIGHT;
		data->fly_count--;
	}
	data->done[0] = 0U;
	data->done[1] = 0U;
}

static void core_clock(const struct device *dev, bool on);

static void dma_done(const struct device *dma, void *user_data, uint32_t channel, int status)
{
	const struct device *dev = user_data;
	const struct i2s_fx3_config *cfg = dev->config;
	struct i2s_fx3_data *data = dev->data;
	bool stereo = data->cfg.channels == 2U;

	ARG_UNUSED(dma);

	if (status < 0) {
		LOG_ERR("DMA error %d on socket %u", status, channel);
		wr(dev, FX3_I2S_INTR_MASK, 0U);
		wr(dev, FX3_I2S_CONFIG, idle_config(data));
		data->state = I2S_STATE_ERROR;
		return;
	}

	int side = channel == cfg->dma_ch[0] ? 0 : 1;

	data->done[side]++;
	/* STOP: once this socket's half of the current block is out, end it. */
	if (data->state == I2S_STATE_STOPPING && !data->drain && data->stop_left[side] > 0U &&
	    --data->stop_left[side] == 0U) {
		(void)dma_stop(cfg->dma_dev, channel);
	}
	while (data->fly_count > 0U && data->done[0] > 0U && (!stereo || data->done[1] > 0U)) {
		k_mem_slab_free(data->cfg.mem_slab, data->fly[data->fly_head].mem);
		data->fly_head = (data->fly_head + 1U) % DMA_INFLIGHT;
		data->fly_count--;
		data->done[0]--;
		if (stereo) {
			data->done[1]--;
		}
	}
	if (data->state == I2S_STATE_RUNNING ||
	    (data->state == I2S_STATE_STOPPING && data->drain)) {
		dma_refill(dev);
	}
}

static int dma_begin(const struct device *dev)
{
	const struct i2s_fx3_config *cfg = dev->config;
	struct i2s_fx3_data *data = dev->data;
	struct dma_block_config blk[2][DMA_INFLIGHT] = {0};
	struct dma_config dcfg = {
		.channel_direction = MEMORY_TO_PERIPHERAL,
		.complete_callback_en = 1,
		.dma_callback = dma_done,
		.user_data = (void *)dev,
	};
	uint32_t n = 0U, max = DMA_INFLIGHT;
	struct tx_item item;
	int ret;

	wr(dev, FX3_I2S_SOCKET, (cfg->dma_ch[1] << 8) | cfg->dma_ch[0]);

	if (dma_get_attribute(cfg->dma_dev, DMA_ATTR_MAX_BLOCK_COUNT, &max) == 0) {
		max = MIN(max, DMA_INFLIGHT);
	}
	data->fly_max = max;
	data->fly_head = 0U;
	data->fly_count = 0U;
	data->done[0] = 0U;
	data->done[1] = 0U;

	while (n < max && k_msgq_get(&data->queue, &item, K_NO_WAIT) == 0) {
		size_t half = half_size(data, item.size);

		for (int c = 0; c < 2; c++) {
			blk[c][n].source_address = (uint32_t)item.mem + (c == 1 ? half : 0U);
			blk[c][n].block_size = half;
			if (n > 0U) {
				blk[c][n - 1U].next_block = &blk[c][n];
			}
		}
		data->fly[n] = item;
		n++;
	}
	data->fly_count = n;

	for (int c = 0; c < (int)data->cfg.channels; c++) {
		dcfg.block_count = n;
		dcfg.head_block = &blk[c][0];
		ret = dma_config(cfg->dma_dev, cfg->dma_ch[c], &dcfg);
		if (ret == 0) {
			ret = dma_start(cfg->dma_dev, cfg->dma_ch[c]);
		}
		if (ret < 0) {
			return ret;
		}
	}
	return 0;
}

static void core_clock(const struct device *dev, bool on)
{
	const struct i2s_fx3_config *cfg = dev->config;

	if (on) {
		(void)clock_control_on(cfg->clock_dev, cfg->clock_subsys);
	} else {
		(void)clock_control_off(cfg->clock_dev, cfg->clock_subsys);
	}
}

static void i2s_fx3_isr(const struct device *dev)
{
	struct i2s_fx3_data *data = dev->data;
	uint32_t ev = rd(dev, FX3_I2S_INTR);

	wr(dev, FX3_I2S_INTR, ev);

	if ((ev & ST_ERROR) != 0U) {
		uint32_t code = FIELD_GET(ST_ERROR_CODE, rd(dev, FX3_I2S_STATUS));
		bool underflow = code == ERR_UNDERFLOW_LEFT || code == ERR_UNDERFLOW_RIGHT;
		/* DMA mode: an underflow while stopping means everything is out. */
		bool done = underflow &&
			    (use_dma(dev) ? data->state == I2S_STATE_STOPPING : data->last_queued);

		wr(dev, FX3_I2S_INTR_MASK, 0U);
		wr(dev, FX3_I2S_CONFIG, idle_config(data));
		/*
		 * Clearing ENABLE completes the current sample, in step with the
		 * core clock (10.18.1). Gating the clock before BUSY clears froze
		 * that sample half sent, and it went out (SCK and WS, no data) as
		 * soon as configure ran the clock again: one sample time at most.
		 */
		(void)wait_status(dev, ST_BUSY, 0U);
		/* The clear takes effect only while the core clock runs. */
		wr(dev, FX3_I2S_STATUS, ST_ERROR);
		for (int i = 0; i < 1000 && (rd(dev, FX3_I2S_STATUS) & ST_ERROR) != 0U; i++) {
		}
		wr(dev, FX3_I2S_INTR, ~0U);
		data->last_queued = false;
		if (use_dma(dev)) {
			dma_flush(dev);
		}
		core_clock(dev, false);
		if (done) {
			data->state = I2S_STATE_READY;
		} else {
			LOG_ERR("error code %u", code);
			data->state = I2S_STATE_ERROR;
		}
		return;
	}

	if (!use_dma(dev)) {
		fill(dev);
	}
}

/* TRM 10.18.10: hold reset for at least 10 us, then wait for ACTIVE. Core clock on. */
static void block_reset(const struct device *dev)
{
	wr(dev, FX3_I2S_POWER, 0U);
	k_busy_wait(10);
	wr(dev, FX3_I2S_POWER, POWER_RESETN);
	while ((rd(dev, FX3_I2S_POWER) & POWER_ACTIVE) == 0U) {
	}
}

static int i2s_fx3_configure(const struct device *dev, enum i2s_dir dir,
			     const struct i2s_config *i2s_cfg)
{
	const struct i2s_fx3_config *cfg = dev->config;
	struct i2s_fx3_data *data = dev->data;
	uint32_t hw = 0U;
	uint32_t width;
	uint32_t sck_per_ws;

	if (dir != I2S_DIR_TX) {
		return -ENOSYS; /* transmitter only */
	}

	if (data->state != I2S_STATE_NOT_READY && data->state != I2S_STATE_READY) {
		return -EINVAL;
	}

	if (i2s_cfg->frame_clk_freq == 0U) {
		flush_queue(data);
		data->state = I2S_STATE_NOT_READY;
		return 0;
	}

	if ((i2s_cfg->options & (I2S_OPT_BIT_CLK_TARGET | I2S_OPT_FRAME_CLK_TARGET |
				 I2S_OPT_LOOPBACK | I2S_OPT_PINGPONG)) != 0U) {
		return -EINVAL; /* controller only, no loopback or ping-pong */
	}

	if ((i2s_cfg->format & (I2S_FMT_BIT_CLK_INV | I2S_FMT_FRAME_CLK_INV)) != 0U) {
		return -EINVAL;
	}

	switch (i2s_cfg->format & I2S_FMT_DATA_FORMAT_MASK) {
	case I2S_FMT_DATA_FORMAT_I2S:
		hw |= CFG_MODE(CFG_MODE_I2S);
		break;
	case I2S_FMT_DATA_FORMAT_LEFT_JUSTIFIED:
		hw |= CFG_MODE(CFG_MODE_LEFT);
		break;
	case I2S_FMT_DATA_FORMAT_RIGHT_JUSTIFIED:
		hw |= CFG_MODE(CFG_MODE_RIGHT);
		break;
	default:
		return -EINVAL;
	}

	if ((i2s_cfg->format & I2S_FMT_DATA_ORDER_LSB) != 0U) {
		hw |= CFG_ENDIAN_LSB;
	}

	switch (i2s_cfg->word_size) {
	case 8:
		width = 0U;
		data->sample_bytes = 1U;
		break;
	case 16:
		width = 1U;
		data->sample_bytes = 2U;
		break;
	case 24:
		width = 3U;
		data->sample_bytes = 4U;
		break;
	case 32:
		width = 4U;
		data->sample_bytes = 4U;
		break;
	default:
		return -EINVAL;
	}
	hw |= CFG_BIT_WIDTH(width);

	if (use_dma(dev)) {
		if (i2s_cfg->block_size > sizeof(data->scratch) &&
		    (i2s_cfg->channels == 2U || i2s_cfg->word_size == 24U)) {
			return -EINVAL; /* split through the scratch buffer */
		}
		hw |= CFG_DMA_MODE;
	}

	if (i2s_cfg->word_size == 24U) {
		hw |= CFG_FIXED_SCK;
		sck_per_ws = 64U;
	} else {
		sck_per_ws = 2U * i2s_cfg->word_size;
	}

	if (i2s_cfg->channels == 1U) {
		hw |= CFG_MONO;
	} else if (i2s_cfg->channels != 2U) {
		return -EINVAL;
	}

	size_t frame = data->sample_bytes * i2s_cfg->channels;

	if (i2s_cfg->mem_slab == NULL || i2s_cfg->block_size < frame ||
	    i2s_cfg->block_size % frame != 0U) {
		return -EINVAL;
	}

	uint32_t core_hz = i2s_cfg->frame_clk_freq * sck_per_ws * CORE_PER_SCK;
	int ret = clock_control_set_rate(cfg->clock_dev, cfg->clock_subsys,
					 (clock_control_subsys_rate_t)(uintptr_t)core_hz);

	if (ret < 0) {
		return ret;
	}

	uint32_t actual;

	if (clock_control_get_rate(cfg->clock_dev, cfg->clock_subsys, &actual) == 0) {
		LOG_DBG("core clock %u Hz for %u Hz (%u Hz frame clock)", actual, core_hz,
			actual / (sck_per_ws * CORE_PER_SCK));
	}

	core_clock(dev, true);
	ret = wait_status(dev, ST_BUSY, 0U);
	if (ret == 0 && FIELD_GET(CFG_MODE_MASK, hw) != FIELD_GET(CFG_MODE_MASK, data->hw_config)) {
		/*
		 * A new format: reset the block. Otherwise, in register mode,
		 * a stream after one with the other WS polarity (I2S vs.
		 * left/right-justified) started one slot off (seen on hardware).
		 */
		block_reset(dev);
	}
	core_clock(dev, false);
	if (ret < 0) {
		return ret;
	}

	data->hw_config = hw;
	data->cfg = *i2s_cfg;
	wr(dev, FX3_I2S_CONFIG, hw & ~CFG_DMA_MODE);
	data->state = I2S_STATE_READY;

	return 0;
}

static const struct i2s_config *i2s_fx3_config_get(const struct device *dev, enum i2s_dir dir)
{
	struct i2s_fx3_data *data = dev->data;

	if (dir != I2S_DIR_TX || data->state == I2S_STATE_NOT_READY) {
		return NULL;
	}
	return &data->cfg;
}

static int i2s_fx3_read(const struct device *dev, void **mem_block, size_t *size)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(mem_block);
	ARG_UNUSED(size);

	return -ENOSYS;
}

static int i2s_fx3_write(const struct device *dev, void *mem_block, size_t size)
{
	struct i2s_fx3_data *data = dev->data;
	struct tx_item item = {.mem = mem_block, .size = size};

	if (data->state != I2S_STATE_READY && data->state != I2S_STATE_RUNNING) {
		return -EIO;
	}

	if (size > data->cfg.block_size || size < data->sample_bytes * data->cfg.channels) {
		return -EINVAL;
	}

	if (use_dma(dev)) {
		size_t frame = data->sample_bytes * data->cfg.channels;

		if (size % frame != 0U) {
			return -EINVAL;
		}
		if (needs_split(data)) {
			int ret = split_block(data, mem_block, size);

			if (ret < 0) {
				return ret;
			}
			item.size = (size_t)ret;
		}
	}

	int ret = k_msgq_put(&data->queue, &item, SYS_TIMEOUT_MS(data->cfg.timeout));

	if (ret < 0) {
		return ret;
	}

	if (data->state == I2S_STATE_RUNNING) {
		unsigned int key = irq_lock();

		if (use_dma(dev)) {
			dma_refill(dev);
		} else {
			fill(dev);
		}
		irq_unlock(key);
	}
	return 0;
}

/* Disable now, drop the FIFO contents and wait for the block to go idle. */
/*
 * Empty both FIFOs (TX_CLEAR with ENABLE = 0, then wait for TX*_DONE; TRM
 * 10.18.1). Core clock on. A stream that ends on an underflow of one
 * channel can leave a sample in the other FIFO, which would otherwise go
 * out first in the next stream and shift the channels by one slot (seen on
 * hardware in register mode).
 */
static void clear_fifos(const struct device *dev)
{
	struct i2s_fx3_data *data = dev->data;

	(void)wait_status(dev, ST_BUSY, 0U);
	wr(dev, FX3_I2S_CONFIG, idle_config(data) | CFG_TX_CLEAR);
	(void)wait_status(dev, ST_TXL_DONE | ST_TXR_DONE, ST_TXL_DONE | ST_TXR_DONE);
	wr(dev, FX3_I2S_CONFIG, idle_config(data));
}

static void hard_stop(const struct device *dev)
{
	struct i2s_fx3_data *data = dev->data;

	wr(dev, FX3_I2S_INTR_MASK, 0U);
	wr(dev, FX3_I2S_CONFIG, idle_config(data));
	if (use_dma(dev)) {
		dma_flush(dev);
	}
	core_clock(dev, true);
	clear_fifos(dev);
	wr(dev, FX3_I2S_STATUS, ST_ERROR);
	wr(dev, FX3_I2S_INTR, ~0U);
	data->last_queued = false;
	core_clock(dev, false);
}

static int i2s_fx3_trigger(const struct device *dev, enum i2s_dir dir, enum i2s_trigger_cmd cmd)
{
	struct i2s_fx3_data *data = dev->data;
	unsigned int key;
	int ret = 0;

	if (dir != I2S_DIR_TX) {
		return -ENOSYS;
	}

	key = irq_lock();

	switch (cmd) {
	case I2S_TRIGGER_START:
		if (data->state != I2S_STATE_READY) {
			ret = -EIO;
			break;
		}
		if (data->cur.mem == NULL && k_msgq_num_used_get(&data->queue) == 0U) {
			ret = -EIO;
			break;
		}
		core_clock(dev, true);
		clear_fifos(dev);
		wr(dev, FX3_I2S_STATUS, ST_ERROR);
		wr(dev, FX3_I2S_INTR, ~0U);
		data->last_queued = false;
		if (use_dma(dev)) {
			ret = dma_begin(dev);
			if (ret < 0) {
				LOG_ERR("DMA start failed: %d", ret);
				dma_flush(dev);
				flush_queue(data);
				core_clock(dev, false);
				data->state = I2S_STATE_ERROR;
				break;
			}
			data->state = I2S_STATE_RUNNING;
			wr(dev, FX3_I2S_INTR_MASK, ST_ERROR);
			wr(dev, FX3_I2S_CONFIG, data->hw_config);
			wr(dev, FX3_I2S_CONFIG, data->hw_config | CFG_ENABLE);
			break;
		}
		data->state = I2S_STATE_RUNNING;
		fill(dev);
		wr(dev, FX3_I2S_INTR_MASK, ST_ERROR | ST_TXL_HALF);
		wr(dev, FX3_I2S_CONFIG, data->hw_config | CFG_ENABLE);
		break;

	case I2S_TRIGGER_STOP:
	case I2S_TRIGGER_DRAIN:
		if (data->state != I2S_STATE_RUNNING) {
			ret = -EIO;
			break;
		}
		data->state = I2S_STATE_STOPPING;
		data->drain = cmd == I2S_TRIGGER_DRAIN;
		if (!data->drain) {
			/* STOP: the block being sent is finished, the queued ones dropped. */
			struct tx_item item;

			while (k_msgq_get(&data->queue, &item, K_NO_WAIT) == 0) {
				k_mem_slab_free(data->cfg.mem_slab, item.mem);
			}
		}
		if (use_dma(dev)) {
			/*
			 * STOP: once each socket's half of the current block is
			 * out, stop it (in dma_done); the blocks already on the
			 * DMA ring are freed at the end.
			 */
			if (!data->drain) {
				const struct i2s_fx3_config *cfg = dev->config;

				for (int c = 0; c < (int)data->cfg.channels; c++) {
					/* A socket already past the block stops now. */
					data->stop_left[c] = data->done[c] > 0U ? 0U : 1U;
					if (data->stop_left[c] == 0U) {
						(void)dma_stop(cfg->dma_dev, cfg->dma_ch[c]);
					}
				}
			}
			break;
		}
		fill(dev);
		break;

	case I2S_TRIGGER_DROP:
		if (data->state == I2S_STATE_NOT_READY) {
			ret = -EIO;
			break;
		}
		irq_unlock(key);
		hard_stop(dev);
		key = irq_lock();
		flush_queue(data);
		data->state = I2S_STATE_READY;
		break;

	case I2S_TRIGGER_PREPARE:
		if (data->state != I2S_STATE_ERROR) {
			ret = -EIO;
			break;
		}
		irq_unlock(key);
		hard_stop(dev);
		key = irq_lock();
		flush_queue(data);
		data->state = I2S_STATE_READY;
		break;

	default:
		ret = -EINVAL;
		break;
	}

	irq_unlock(key);
	return ret;
}

static DEVICE_API(i2s, i2s_fx3_api) = {
	.configure = i2s_fx3_configure,
	.config_get = i2s_fx3_config_get,
	.read = i2s_fx3_read,
	.write = i2s_fx3_write,
	.trigger = i2s_fx3_trigger,
};

static int i2s_fx3_init(const struct device *dev)
{
	const struct i2s_fx3_config *cfg = dev->config;
	struct i2s_fx3_data *data = dev->data;
	int ret;

	k_msgq_init(&data->queue, (char *)data->items, sizeof(struct tx_item),
		    ARRAY_SIZE(data->items));

	if (!device_is_ready(cfg->clock_dev)) {
		return -ENODEV;
	}

	/*
	 * A rate is needed before the clock may run; set_rate is redone by
	 * configure. With an external MCLK the rate is fixed and this one is
	 * refused (-ENOTSUP): nothing to set then.
	 */
	ret = clock_control_set_rate(
		cfg->clock_dev, cfg->clock_subsys,
		(clock_control_subsys_rate_t)(uintptr_t)(8000U * 64U * CORE_PER_SCK));
	if (ret < 0 && ret != -ENOTSUP) {
		return ret;
	}
	ret = clock_control_on(cfg->clock_dev, cfg->clock_subsys);
	if (ret < 0) {
		return ret;
	}

	block_reset(dev);
	core_clock(dev, false);

	ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}

	wr(dev, FX3_I2S_INTR_MASK, 0U);
	wr(dev, FX3_I2S_INTR, ~0U);
	cfg->irq_config();
	data->state = I2S_STATE_NOT_READY;

	return 0;
}

#define I2S_FX3_INIT(n)                                                                            \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	static void i2s_fx3_irq_config_##n(void)                                                   \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), i2s_fx3_isr,                \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
	static const struct i2s_fx3_config i2s_fx3_config_##n = {                                  \
		.base = DT_INST_REG_ADDR(n),                                                       \
		IF_ENABLED(DT_INST_NODE_HAS_PROP(n, dmas), (                               \
		.dma_dev = DEVICE_DT_GET(DT_INST_DMAS_CTLR_BY_NAME(n, tx_left)),           \
		.dma_ch = {DT_INST_DMAS_CELL_BY_NAME(n, tx_left, channel),                 \
			   DT_INST_DMAS_CELL_BY_NAME(n, tx_right, channel)},               \
		)) .pcfg = \
						  PINCTRL_DT_INST_DEV_CONFIG_GET(n),               \
				 .clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),               \
				 .clock_subsys =                                                   \
					 (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, id),       \
				 .irq_config = i2s_fx3_irq_config_##n,                             \
			 };                                                                        \
	static struct i2s_fx3_data i2s_fx3_data_##n;                                               \
	DEVICE_DT_INST_DEFINE(n, i2s_fx3_init, NULL, &i2s_fx3_data_##n, &i2s_fx3_config_##n,       \
			      POST_KERNEL, CONFIG_I2S_INIT_PRIORITY, &i2s_fx3_api);

DT_INST_FOREACH_STATUS_OKAY(I2S_FX3_INIT)
