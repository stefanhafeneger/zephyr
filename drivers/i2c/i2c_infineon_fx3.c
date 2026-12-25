/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon EZ-USB FX3 I2C controller (LPP block), interrupt-driven, in register
 * mode or, for longer data phases when the devicetree node has dmas, DMA mode.
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F):
 * - 8.2.1: the core clock runs at 10x the bit rate; 100 kHz uses a 50% duty
 *   cycle (I2C_100KHz), 400 kHz and 1 MHz 40/60. Clock first, then release
 *   the block reset and wait for ACTIVE, then ENABLE.
 * - 8.2.2, 8.2.3: a command is a preamble of 1-8 bytes (slave address, maybe
 *   register address, maybe a repeated START and the address again) followed
 *   by a data phase of I2C_BYTE_COUNT bytes in one direction. START and STOP
 *   after preamble byte x come from I2C_PREAMBLE_CTRL bit x and 8 + x.
 * - 10.19: registers. Error codes 0-7: NAK on that preamble byte, 8: NAK in
 *   the data phase. ERROR, TIMEOUT and LOST_ARBITRATION are sticky.
 * - 10.19.3: an I2C_INTR bit is set when the matching STATUS bit asserts and
 *   is cleared by writing 1, so the ISR clears first and then refills the TX
 *   FIFO or drains the RX FIFO for as long as STATUS allows. RX_DATA and
 *   TX_SPACE then raise a new edge for the next byte; TX_DONE (FIFO and
 *   shifter empty) marks the end of a write.
 *
 * A Zephyr message sequence maps onto commands as follows: consecutive writes
 * (no RESTART between them) become one write data phase; writes of up to 6
 * bytes followed by a read with RESTART become one preamble
 * [addr+W, bytes..., START, addr+R] and a read data phase. That covers
 * i2c_write, i2c_read, i2c_write_read and i2c_burst_write. Other repeated
 * START sequences return -ENOTSUP. Every command ends with STOP.
 * The command sequence (preamble data, clear status, byte count, command,
 * then PREAMBLE_VALID; the first egress byte loaded before the command;
 * completion when BUSY and PREAMBLE_VALID have cleared) follows the SDK's
 * register-mode transfer functions.
 *
 * DMA mode (8.2.3.3-8.2.3.5, 10.19.1 DMA_MODE, 10.19.16 I2C_SOCKET): a data
 * phase of at least FX3_I2C_DMA_MIN bytes goes through the DMA sockets, a
 * read as one ingress block, a write as one egress block per message. The
 * preamble is the same; I2C_BYTE_COUNT ends the data phase, signalled by
 * RX_DONE or TX_DONE (BYTES_TRANSFERRED = BYTE_COUNT). The block sends the
 * DMA adapter no end of packet, so stopping the ingress channel wraps its
 * partly filled buffer up. DMA_MODE changes only while the block is
 * disabled, so it is switched between commands when needed.
 */

#define DT_DRV_COMPAT infineon_fx3_i2c

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(i2c_infineon_fx3, CONFIG_I2C_LOG_LEVEL);

#include "i2c-priv.h"

#define FX3_I2C_CONFIG         0x000U
#define FX3_I2C_STATUS         0x004U
#define FX3_I2C_INTR           0x008U
#define FX3_I2C_INTR_MASK      0x00CU
#define FX3_I2C_TIMEOUT        0x010U
#define FX3_I2C_PREAMBLE_CTRL  0x018U
#define FX3_I2C_PREAMBLE_DATA0 0x01CU
#define FX3_I2C_PREAMBLE_DATA1 0x020U
#define FX3_I2C_PREAMBLE_RPT   0x024U
#define FX3_I2C_COMMAND        0x028U
#define FX3_I2C_EGRESS_DATA    0x02CU
#define FX3_I2C_INGRESS_DATA   0x030U
#define FX3_I2C_BYTE_COUNT     0x038U
#define FX3_I2C_SOCKET         0x040U
#define FX3_I2C_POWER          0x3F4U

/* I2C_CONFIG */
#define CFG_ENABLE   BIT(31)
#define CFG_TX_CLEAR BIT(30)
#define CFG_RX_CLEAR BIT(29)
#define CFG_100KHZ   BIT(2)
#define CFG_DMA_MODE BIT(0)

/* I2C_STATUS (and I2C_INTR for bits 8:0) */
#define ST_BUS_BUSY         BIT(29)
#define ST_BUSY             BIT(28)
#define ST_ERROR_CODE       GENMASK(27, 24)
#define ST_ERROR            BIT(8)
#define ST_LOST_ARBITRATION BIT(7)
#define ST_TIMEOUT          BIT(6)
#define ST_TX_SPACE         BIT(4)
#define ST_TX_DONE          BIT(3)
#define ST_RX_DATA          BIT(1)
#define ST_RX_DONE          BIT(0)
#define ST_FAIL             (ST_ERROR | ST_LOST_ARBITRATION | ST_TIMEOUT)

/* I2C_COMMAND */
#define CMD_READ           BIT(28)
#define CMD_START_FIRST    BIT(7)
#define CMD_STOP_LAST      BIT(6)
#define CMD_NAK_LAST       BIT(5)
#define CMD_PREAMBLE_VALID BIT(4)
#define CMD_PREAMBLE_LEN   GENMASK(3, 0)

#define POWER_RESETN BIT(31)
#define POWER_ACTIVE BIT(0)

#define FX3_I2C_CORE_CLK_RATIO 10U
#define FX3_I2C_PREAMBLE_MAX   8U
#define FX3_I2C_WAIT_MS        100U
#define FX3_I2C_DMA_MIN        16U     /* shorter data phases use the FIFO */
#define FX3_I2C_DMA_MAX        0xFFF0U /* largest DMA buffer (10.25.10) */

#define I2C_FX3_DMA DT_ANY_INST_HAS_PROP_STATUS_OKAY(dmas)

struct i2c_fx3_config {
	uintptr_t base;
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
	uint32_t bitrate;
	void (*irq_config)(void);
#if I2C_FX3_DMA
	const struct device *dma_dev; /* NULL: register mode only */
	uint32_t dma_tx;
	uint32_t dma_rx;
#endif
};

struct i2c_fx3_data {
	struct k_sem lock;
	struct k_sem done;
	uint32_t dev_config;
	/* The command in progress, shared with the ISR. */
	struct i2c_msg *msgs;
	uint8_t nbufs;
	uint8_t bi;
	uint32_t off;
	bool read;
	int result;
	/* I2C_INTR bits the ISR has acknowledged during the command. */
	uint32_t events;
#if I2C_FX3_DMA
	bool dma_mode;   /* I2C_CONFIG.DMA_MODE is set */
	bool dma_cmd;    /* the command in progress uses DMA */
	bool dma_failed; /* the last DMA command failed: reset the block */
#endif
};

static inline uint32_t rd(const struct device *dev, uint32_t off)
{
	const struct i2c_fx3_config *cfg = dev->config;

	return sys_read32(cfg->base + off);
}

static inline void wr(const struct device *dev, uint32_t off, uint32_t val)
{
	const struct i2c_fx3_config *cfg = dev->config;

	sys_write32(val, cfg->base + off);
}

static int wait_idle(const struct device *dev, uint32_t busy_mask)
{
	int64_t end = k_uptime_get() + FX3_I2C_WAIT_MS;

	while ((rd(dev, FX3_I2C_STATUS) & busy_mask) != 0U ||
	       (rd(dev, FX3_I2C_COMMAND) & CMD_PREAMBLE_VALID) != 0U) {
		if ((rd(dev, FX3_I2C_STATUS) & ST_FAIL) != 0U) {
			return -EIO;
		}
		if (k_uptime_get() > end) {
			return -ETIMEDOUT;
		}
	}
	return 0;
}

/*
 * After a failure: stop the block, empty the FIFOs and start it again.
 * A write that fails on the address leaves its preloaded bytes in the TX FIFO;
 * they would otherwise go out ahead of the next write's data. TX_CLEAR and
 * RX_CLEAR work only with ENABLE = 0 and must stay set until TX_DONE asserts
 * and RX_DATA clears (10.19.1).
 */
static void recover(const struct device *dev)
{
	/* Restart in register mode; the next DMA command switches back. */
	uint32_t cfg = rd(dev, FX3_I2C_CONFIG) &
		       ~(CFG_ENABLE | CFG_TX_CLEAR | CFG_RX_CLEAR | CFG_DMA_MODE);
	int64_t end = k_uptime_get() + FX3_I2C_WAIT_MS;

	wr(dev, FX3_I2C_INTR_MASK, 0U);
	while ((rd(dev, FX3_I2C_STATUS) & ST_BUSY) != 0U && k_uptime_get() <= end) {
	}
	wr(dev, FX3_I2C_CONFIG, cfg);
	wr(dev, FX3_I2C_BYTE_COUNT, 0U);
	wr(dev, FX3_I2C_CONFIG, cfg | CFG_TX_CLEAR | CFG_RX_CLEAR);
	while (((rd(dev, FX3_I2C_STATUS) & ST_TX_DONE) == 0U ||
		(rd(dev, FX3_I2C_STATUS) & ST_RX_DATA) != 0U) &&
	       k_uptime_get() <= end) {
	}
	if (k_uptime_get() > end) {
		LOG_ERR("FIFO clear timed out, status 0x%08x", rd(dev, FX3_I2C_STATUS));
	}
	wr(dev, FX3_I2C_CONFIG, cfg);
#if I2C_FX3_DMA
	struct i2c_fx3_data *data = dev->data;

	/*
	 * After a failed DMA command the block must be reset (8.2.3.5): with only
	 * the FIFOs cleared, later DMA writes send stale bytes ahead of their data.
	 */
	if (data->dma_failed) {
		wr(dev, FX3_I2C_POWER, 0U);
		k_busy_wait(10);
		wr(dev, FX3_I2C_POWER, POWER_RESETN);
		while ((rd(dev, FX3_I2C_POWER) & POWER_ACTIVE) == 0U && k_uptime_get() <= end) {
		}
		wr(dev, FX3_I2C_TIMEOUT, UINT32_MAX);
		wr(dev, FX3_I2C_INTR_MASK, 0U);
		wr(dev, FX3_I2C_CONFIG, cfg);
		data->dma_failed = false;
	}
	data->dma_mode = false;
#endif
	wr(dev, FX3_I2C_STATUS, ST_FAIL);
	wr(dev, FX3_I2C_INTR, ~0U);
	wr(dev, FX3_I2C_CONFIG, cfg | CFG_ENABLE);
}

/* Skip empty buffers so (bi, off) points at the next data byte, if any. */
static bool next_byte(struct i2c_fx3_data *data)
{
	while (data->bi < data->nbufs && data->off >= data->msgs[data->bi].len) {
		data->bi++;
		data->off = 0U;
	}
	return data->bi < data->nbufs;
}

/* Move data between the FIFO and the buffers; true when the command is over. */
static bool service(const struct device *dev)
{
	struct i2c_fx3_data *data = dev->data;
	uint32_t st;

	for (;;) {
		st = rd(dev, FX3_I2C_STATUS);
		if ((st & ST_FAIL) != 0U) {
			data->result = -EIO;
			return true;
		}
		if (!next_byte(data)) {
			break;
		}
		if (data->read) {
			if ((st & ST_RX_DATA) == 0U) {
				return false;
			}
			data->msgs[data->bi].buf[data->off++] =
				(uint8_t)rd(dev, FX3_I2C_INGRESS_DATA);
		} else {
			if ((st & ST_TX_SPACE) == 0U) {
				return false;
			}
			wr(dev, FX3_I2C_EGRESS_DATA, data->msgs[data->bi].buf[data->off++]);
		}
	}

	/*
	 * All bytes moved: a read is complete, a write once the FIFO has drained.
	 * TX_DONE is not sticky and may already be gone at a high bus speed, so
	 * its latched interrupt counts too (the caller then waits for BUSY to clear).
	 */
	if (data->read || ((st | data->events | rd(dev, FX3_I2C_INTR)) & ST_TX_DONE) != 0U) {
		data->result = 0;
		return true;
	}
	return false;
}

#if I2C_FX3_DMA
/* DMA command: over on an error, or on RX_DONE/TX_DONE. */
static bool dma_service(const struct device *dev)
{
	struct i2c_fx3_data *data = dev->data;
	uint32_t ev = data->events | rd(dev, FX3_I2C_INTR);

	if (((ev | rd(dev, FX3_I2C_STATUS)) & ST_FAIL) != 0U) {
		data->result = -EIO;
		return true;
	}
	if ((ev & (data->read ? ST_RX_DONE : ST_TX_DONE)) != 0U) {
		data->result = 0;
		return true;
	}
	return false;
}

/* Switch I2C_CONFIG.DMA_MODE, which changes only while disabled (10.19.1). */
static void set_dma_mode(const struct device *dev, bool on)
{
	struct i2c_fx3_data *data = dev->data;
	uint32_t c = rd(dev, FX3_I2C_CONFIG) & ~CFG_ENABLE;

	if (data->dma_mode == on) {
		return;
	}
	wr(dev, FX3_I2C_CONFIG, c);
	(void)wait_idle(dev, ST_BUSY);
	c = on ? (c | CFG_DMA_MODE) : (c & ~CFG_DMA_MODE);
	wr(dev, FX3_I2C_CONFIG, c);
	wr(dev, FX3_I2C_CONFIG, c | CFG_ENABLE);
	data->dma_mode = on;
}

/* Queue the data phase on the egress or ingress channel. */
static int dma_setup(const struct device *dev, bool read, struct i2c_msg *msgs, uint8_t nbufs)
{
	const struct i2c_fx3_config *cfg = dev->config;
	struct dma_block_config blk[CONFIG_DMA_INFINEON_FX3_DESCRIPTORS] = {0};
	struct dma_config dcfg = {
		.channel_direction = read ? PERIPHERAL_TO_MEMORY : MEMORY_TO_PERIPHERAL,
		.head_block = &blk[0],
	};
	uint32_t ch = read ? cfg->dma_rx : cfg->dma_tx;
	int ret;

	for (uint8_t i = 0; i < nbufs; i++) {
		if (msgs[i].len == 0U) {
			continue;
		}
		struct dma_block_config *b = &blk[dcfg.block_count];

		if (read) {
			b->dest_address = (uint32_t)(uintptr_t)msgs[i].buf;
		} else {
			b->source_address = (uint32_t)(uintptr_t)msgs[i].buf;
		}
		b->block_size = msgs[i].len;
		if (dcfg.block_count > 0U) {
			blk[dcfg.block_count - 1U].next_block = b;
		}
		dcfg.block_count++;
	}
	wr(dev, FX3_I2C_SOCKET, (cfg->dma_rx << 8) | cfg->dma_tx);
	ret = dma_config(cfg->dma_dev, ch, &dcfg);
	if (ret == 0) {
		ret = dma_start(cfg->dma_dev, ch);
	}
	return ret;
}

/* Whether the data phase of a command goes through DMA. */
static bool want_dma(const struct device *dev, bool read, struct i2c_msg *msgs, uint8_t nbufs,
		     uint32_t len)
{
	const struct i2c_fx3_config *cfg = dev->config;

	if (cfg->dma_dev == NULL || len < FX3_I2C_DMA_MIN ||
	    nbufs > CONFIG_DMA_INFINEON_FX3_DESCRIPTORS || (read && nbufs != 1U)) {
		return false;
	}
	for (uint8_t i = 0; i < nbufs; i++) {
		if (msgs[i].len > FX3_I2C_DMA_MAX) {
			return false;
		}
	}
#ifdef CONFIG_DCACHE
	/*
	 * With the DCache, the DMA driver takes only receive blocks of whole
	 * cache lines; other reads run in register mode.
	 */
	if (read &&
	    (((uintptr_t)msgs[0].buf | msgs[0].len) & (CONFIG_DCACHE_LINE_SIZE - 1U)) != 0U) {
		return false;
	}
#endif
	return true;
}
#endif /* I2C_FX3_DMA */

static void i2c_fx3_isr(const struct device *dev)
{
	struct i2c_fx3_data *data = dev->data;

	/* Acknowledge first, so an edge during servicing is not lost. */
	uint32_t ev = rd(dev, FX3_I2C_INTR);

	wr(dev, FX3_I2C_INTR, ev);
	data->events |= ev;

#if I2C_FX3_DMA
	if (data->dma_cmd) {
		if (dma_service(dev)) {
			wr(dev, FX3_I2C_INTR_MASK, 0U);
			k_sem_give(&data->done);
		}
		return;
	}
#endif
	if (service(dev)) {
		wr(dev, FX3_I2C_INTR_MASK, 0U);
		k_sem_give(&data->done);
	}
}

#if I2C_FX3_DMA
/* Start a DMA command whose channel is set up, and wait for its end. */
static int run_dma_command(const struct device *dev, uint32_t cmd, uint32_t len)
{
	const struct i2c_fx3_config *cfg = dev->config;
	struct i2c_fx3_data *data = dev->data;
	uint32_t ch = data->read ? cfg->dma_rx : cfg->dma_tx;
	struct dma_status st;
	int ret;

	wr(dev, FX3_I2C_COMMAND, cmd);
	wr(dev, FX3_I2C_COMMAND, cmd | CMD_PREAMBLE_VALID);

	unsigned int key = irq_lock();

	wr(dev, FX3_I2C_INTR_MASK, ST_FAIL | (data->read ? ST_RX_DONE : ST_TX_DONE));
	if (dma_service(dev)) {
		wr(dev, FX3_I2C_INTR_MASK, 0U);
		k_sem_give(&data->done);
	}
	irq_unlock(key);

	(void)k_sem_take(&data->done, K_MSEC(FX3_I2C_WAIT_MS + len / 8U));
	wr(dev, FX3_I2C_INTR_MASK, 0U);
	ret = data->result;
	if (ret == 0) {
		ret = wait_idle(dev, ST_BUSY);
	}
	/* Stopping the ingress channel wraps the last, partly filled buffer up. */
	(void)dma_stop(cfg->dma_dev, ch);
	if (ret == 0 && data->read &&
	    (dma_get_status(cfg->dma_dev, ch, &st) < 0 || st.total_copied != len)) {
		LOG_ERR("read: %u of %u bytes arrived", (uint32_t)st.total_copied, len);
		ret = -EIO;
	}
	if (ret == 0 && (rd(dev, FX3_I2C_STATUS) & ST_FAIL) != 0U) {
		ret = -EIO;
	}
	data->dma_cmd = false;
	data->dma_failed = ret < 0;
	return ret;
}
#endif /* I2C_FX3_DMA */

/*
 * Run one command: @p pre (1-8 bytes) then the data bytes of the @p nbufs
 * messages in @p msgs, read or written, then STOP.
 */
static int run_command(const struct device *dev, const uint8_t *pre, uint32_t pre_len,
		       uint16_t pre_ctrl, bool read, struct i2c_msg *msgs, uint8_t nbufs)
{
	struct i2c_fx3_data *data = dev->data;
	uint32_t pre_words[2] = {0U, 0U};
	uint32_t len = 0U;
	uint32_t cmd;
	int ret;

	for (uint8_t i = 0; i < nbufs; i++) {
		len += msgs[i].len;
	}

	ret = wait_idle(dev, ST_BUSY | ST_BUS_BUSY);
	if (ret < 0) {
		return ret;
	}

#if I2C_FX3_DMA
	const struct i2c_fx3_config *cfg = dev->config;

	data->dma_cmd = want_dma(dev, read, msgs, nbufs, len);
	if (cfg->dma_dev != NULL) {
		set_dma_mode(dev, data->dma_cmd);
	}
#endif

	memcpy(pre_words, pre, pre_len);
	wr(dev, FX3_I2C_PREAMBLE_RPT, 0U);
	wr(dev, FX3_I2C_PREAMBLE_DATA0, pre_words[0]);
	wr(dev, FX3_I2C_PREAMBLE_DATA1, pre_words[1]);
	wr(dev, FX3_I2C_COMMAND, 0U);
	wr(dev, FX3_I2C_INTR, ~0U);
	wr(dev, FX3_I2C_STATUS, ST_FAIL);
	wr(dev, FX3_I2C_BYTE_COUNT, len);
	wr(dev, FX3_I2C_PREAMBLE_CTRL, pre_ctrl);

	data->msgs = msgs;
	data->nbufs = nbufs;
	data->bi = 0U;
	data->off = 0U;
	data->read = read;
	data->result = -ETIMEDOUT;
	data->events = 0U;
	k_sem_reset(&data->done);

	cmd = FIELD_PREP(CMD_PREAMBLE_LEN, pre_len) | CMD_START_FIRST | CMD_STOP_LAST;
#if I2C_FX3_DMA
	if (data->dma_cmd) {
		ret = dma_setup(dev, read, msgs, nbufs);
		if (ret < 0) {
			data->dma_cmd = false;
			return ret;
		}
		return run_dma_command(dev, cmd | (read ? (CMD_READ | CMD_NAK_LAST) : 0U), len);
	}
#endif
	if (read) {
		cmd |= CMD_READ | CMD_NAK_LAST;
	} else if (next_byte(data)) {
		/* Load the first byte before starting, so the FIFO never underruns. */
		wr(dev, FX3_I2C_EGRESS_DATA, msgs[data->bi].buf[data->off++]);
	}
	wr(dev, FX3_I2C_COMMAND, cmd);
	wr(dev, FX3_I2C_COMMAND, cmd | CMD_PREAMBLE_VALID);

	if (len == 0U) {
		/* Preamble only: no data events, and it lasts a few byte times. */
		ret = wait_idle(dev, ST_BUSY);
	} else {
		unsigned int key = irq_lock();

		wr(dev, FX3_I2C_INTR_MASK,
		   ST_FAIL | (read ? ST_RX_DATA : (ST_TX_SPACE | ST_TX_DONE)));
		/* Fill or drain what is possible now; the ISR does the rest. */
		if (service(dev)) {
			wr(dev, FX3_I2C_INTR_MASK, 0U);
			k_sem_give(&data->done);
		}
		irq_unlock(key);

		/* About 100 us a byte at 100 kHz; allow for clock stretching. */
		(void)k_sem_take(&data->done, K_MSEC(FX3_I2C_WAIT_MS + len / 8U));
		wr(dev, FX3_I2C_INTR_MASK, 0U);
		ret = data->result;
		if (ret == 0) {
			ret = wait_idle(dev, ST_BUSY);
		}
	}

	if (ret == 0 && (rd(dev, FX3_I2C_STATUS) & ST_FAIL) != 0U) {
		ret = -EIO;
	}
	return ret;
}

static int i2c_fx3_transfer(const struct device *dev, struct i2c_msg *msgs, uint8_t num_msgs,
			    uint16_t addr)
{
	struct i2c_fx3_data *data = dev->data;
	int ret = 0;

	if (addr > 0x7FU) {
		return -ENOTSUP; /* 10-bit addressing not implemented */
	}
	for (uint8_t i = 0; i < num_msgs; i++) {
		if ((msgs[i].flags & I2C_MSG_ADDR_10_BITS) != 0U) {
			return -ENOTSUP;
		}
	}

	k_sem_take(&data->lock, K_FOREVER);

	for (uint8_t i = 0; i < num_msgs && ret == 0;) {
		uint8_t pre[FX3_I2C_PREAMBLE_MAX];
		uint8_t first = i;

		if ((msgs[i].flags & I2C_MSG_READ) != 0U) {
			/* A read on its own. */
			pre[0] = (uint8_t)(addr << 1) | 1U;
			ret = run_command(dev, pre, 1U, 0U, true, &msgs[i], 1U);
			i++;
			goto next;
		}

		/* Writes up to a STOP, a RESTART or a read. */
		uint32_t wlen = 0U;

		do {
			wlen += msgs[i].len;
			i++;
		} while (i < num_msgs && (msgs[i - 1].flags & I2C_MSG_STOP) == 0U &&
			 (msgs[i].flags & (I2C_MSG_READ | I2C_MSG_RESTART)) == 0U);

		bool to_read = i < num_msgs && (msgs[i - 1].flags & I2C_MSG_STOP) == 0U &&
			       (msgs[i].flags & I2C_MSG_READ) != 0U;

		if (to_read && wlen <= FX3_I2C_PREAMBLE_MAX - 2U) {
			/* write_read: [addr+W, bytes..., START, addr+R], then read. */
			uint32_t n = 0U;

			pre[n++] = (uint8_t)(addr << 1);
			for (uint8_t j = first; j < i; j++) {
				memcpy(&pre[n], msgs[j].buf, msgs[j].len);
				n += msgs[j].len;
			}
			pre[n] = (uint8_t)(addr << 1) | 1U;
			ret = run_command(dev, pre, n + 1U, BIT(n - 1U), true, &msgs[i], 1U);
			i++;
		} else if (to_read) {
			ret = -ENOTSUP; /* repeated START after more than 6 bytes */
		} else {
			pre[0] = (uint8_t)(addr << 1);
			ret = run_command(dev, pre, 1U, 0U, false, &msgs[first], i - first);
		}
next:
		/* Only a STOP may separate commands. */
		if (ret == 0 && i < num_msgs && (msgs[i - 1].flags & I2C_MSG_STOP) == 0U &&
		    (msgs[i].flags & I2C_MSG_RESTART) != 0U) {
			ret = -ENOTSUP;
		}
	}

	if (ret == -EIO || ret == -ETIMEDOUT) {
		LOG_DBG("addr 0x%02x: status 0x%08x", addr, rd(dev, FX3_I2C_STATUS));
		recover(dev);
	}

	k_sem_give(&data->lock);
	return ret;
}

static int apply_config(const struct device *dev, uint32_t dev_config)
{
	const struct i2c_fx3_config *cfg = dev->config;
	uint32_t hz;
	uint32_t val = 0U;
	int ret;

	if ((dev_config & I2C_MODE_CONTROLLER) == 0U || (dev_config & I2C_ADDR_10_BITS) != 0U) {
		return -ENOTSUP;
	}

	switch (I2C_SPEED_GET(dev_config)) {
	case I2C_SPEED_STANDARD:
		hz = I2C_BITRATE_STANDARD;
		val |= CFG_100KHZ;
		break;
	case I2C_SPEED_FAST:
		hz = I2C_BITRATE_FAST;
		break;
	case I2C_SPEED_FAST_PLUS:
		hz = I2C_BITRATE_FAST_PLUS;
		break;
	default:
		return -ENOTSUP;
	}

	/* Change settings only while disabled and idle (10.19.1, 10.19.2). */
	wr(dev, FX3_I2C_CONFIG, rd(dev, FX3_I2C_CONFIG) & ~CFG_ENABLE);
	ret = wait_idle(dev, ST_BUSY);
	if (ret < 0) {
		return ret;
	}

	ret = clock_control_set_rate(
		cfg->clock_dev, cfg->clock_subsys,
		(clock_control_subsys_rate_t)(uintptr_t)(FX3_I2C_CORE_CLK_RATIO * hz));
	if (ret < 0) {
		return ret;
	}

	wr(dev, FX3_I2C_CONFIG, val);
	wr(dev, FX3_I2C_CONFIG, val | CFG_ENABLE);
#if I2C_FX3_DMA
	((struct i2c_fx3_data *)dev->data)->dma_mode = false; /* val has no DMA_MODE */
#endif
	return 0;
}

static int i2c_fx3_configure(const struct device *dev, uint32_t dev_config)
{
	struct i2c_fx3_data *data = dev->data;
	int ret;

	k_sem_take(&data->lock, K_FOREVER);
	ret = apply_config(dev, dev_config);
	if (ret == 0) {
		data->dev_config = dev_config;
	}
	k_sem_give(&data->lock);
	return ret;
}

static int i2c_fx3_get_config(const struct device *dev, uint32_t *dev_config)
{
	struct i2c_fx3_data *data = dev->data;

	*dev_config = data->dev_config;
	return 0;
}

static int i2c_fx3_init(const struct device *dev)
{
	const struct i2c_fx3_config *cfg = dev->config;
	struct i2c_fx3_data *data = dev->data;
	uint32_t dev_config = I2C_MODE_CONTROLLER | i2c_map_dt_bitrate(cfg->bitrate);
	int ret;

	k_sem_init(&data->lock, 1, 1);
	k_sem_init(&data->done, 0, 1);

	if (!device_is_ready(cfg->clock_dev)) {
		return -ENODEV;
	}

	/* A rate must be set before the clock is enabled (divide by 1 is illegal). */
	ret = clock_control_set_rate(
		cfg->clock_dev, cfg->clock_subsys,
		(clock_control_subsys_rate_t)(uintptr_t)(FX3_I2C_CORE_CLK_RATIO *
							 I2C_BITRATE_STANDARD));
	if (ret < 0) {
		return ret;
	}
	ret = clock_control_on(cfg->clock_dev, cfg->clock_subsys);
	if (ret < 0) {
		return ret;
	}

	/* Hold the block in reset for at least 10 us, then release it (10.19.18). */
	wr(dev, FX3_I2C_POWER, 0U);
	k_busy_wait(10);
	wr(dev, FX3_I2C_POWER, POWER_RESETN);
	while ((rd(dev, FX3_I2C_POWER) & POWER_ACTIVE) == 0U) {
	}

	wr(dev, FX3_I2C_INTR_MASK, 0U);
	wr(dev, FX3_I2C_INTR, ~0U);
	wr(dev, FX3_I2C_TIMEOUT, UINT32_MAX);
	cfg->irq_config();

	ret = apply_config(dev, dev_config);
	if (ret < 0) {
		LOG_ERR("unsupported bit rate %u", cfg->bitrate);
		return ret;
	}
	data->dev_config = dev_config;
	return 0;
}

static DEVICE_API(i2c, i2c_fx3_api) = {
	.configure = i2c_fx3_configure,
	.get_config = i2c_fx3_get_config,
	.transfer = i2c_fx3_transfer,
#ifdef CONFIG_I2C_RTIO
	.iodev_submit = i2c_iodev_submit_fallback,
#endif
};

#define I2C_FX3_DMA_CFG(n)                                                                         \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(n, dmas),                                                \
		    (.dma_dev = DEVICE_DT_GET(DT_INST_DMAS_CTLR_BY_NAME(n, tx)),                   \
		     .dma_tx = DT_INST_DMAS_CELL_BY_NAME(n, tx, channel),                          \
		     .dma_rx = DT_INST_DMAS_CELL_BY_NAME(n, rx, channel),),                        \
		    (.dma_dev = NULL,))

/* clang-format off */
#define I2C_FX3_INIT(n)                                                                            \
	static void i2c_fx3_irq_config_##n(void)                                                   \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), i2c_fx3_isr,                \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
	static const struct i2c_fx3_config i2c_fx3_config_##n = {                                  \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_subsys = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, id),                \
		.bitrate = DT_INST_PROP(n, clock_frequency),                                       \
		.irq_config = i2c_fx3_irq_config_##n,                                              \
		IF_ENABLED(I2C_FX3_DMA, (I2C_FX3_DMA_CFG(n)))                                      \
	};                                                                                         \
	static struct i2c_fx3_data i2c_fx3_data_##n;                                               \
	I2C_DEVICE_DT_INST_DEFINE(n, i2c_fx3_init, NULL, &i2c_fx3_data_##n, &i2c_fx3_config_##n,   \
				  POST_KERNEL, CONFIG_I2C_INIT_PRIORITY, &i2c_fx3_api);
/* clang-format on */

DT_INST_FOREACH_STATUS_OKAY(I2C_FX3_INIT)
