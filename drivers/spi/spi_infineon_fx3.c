/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon EZ-USB FX3 SPI controller (LPP block), master only,
 * interrupt-driven, in register mode or, with dmas in the devicetree, DMA
 * mode for 8-bit words.
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F):
 * - 8.3: master only, all four modes, 4-32 bit words, MSB or LSB first,
 *   SCK up to 33 MHz. Clock first, then release the block reset and wait for
 *   ACTIVE, then ENABLE.
 * - 8.3.4, 10.21.1: SSN is driven by firmware (SSNCTRL = 0) through SSN_BIT,
 *   which is "transmitted over SSN line as is": it is the pin level, not
 *   "asserted" (the SDK's CyU3PSpiSetSsnLine(isHigh) sets it for a high
 *   line, and so does the hardware: SSN_BIT = 1 with SSPOL = 0 drives SSN
 *   high). The driver therefore leaves SSPOL clear and computes the level
 *   from SPI_CS_ACTIVE_HIGH itself, keeping SSN at its inactive level
 *   between transactions. With cs-gpios, DESELECT keeps the native SSN
 *   inactive. LOOPBACK returns transmitted data to the receive
 *   FIFO internally (SPI_MODE_LOOP). Configuration changes only with
 *   ENABLE = 0, and LEAD must be non-zero, LAG non-zero when CPHA = 1.
 * - 10.21.2, 10.21.3: 4-word FIFOs; SPI_INTR bits are edges, cleared by
 *   writing 1.
 * The SPI core clock is twice the SPI clock (SDK CyU3PSpiSetClock).
 * Like the SDK's register-mode transfer, every word written to the TX FIFO
 * is matched by one read from the RX FIFO; up to four words are in flight,
 * and the RX_DATA interrupt keeps the transfer going.
 *
 * DMA mode (8.4.2, 10.21.7-9): each contiguous chunk of the buffers is one
 * block on the egress socket (dma "tx") and, if there is a receive buffer,
 * one on the ingress socket ("rx"), with TX_BYTE_COUNT and RX_BYTE_COUNT
 * set to the chunk. Without a transmit buffer, zeros are sent from a small
 * buffer, a chunk at a time. RX_DONE (or TX_DONE without a receive buffer)
 * ends the chunk; the block sends no end of packet, so stopping the ingress
 * channel wraps its last, partly filled, buffer up.
 */

#define DT_DRV_COMPAT infineon_fx3_spi

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/irq.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(spi_infineon_fx3, CONFIG_SPI_LOG_LEVEL);

#include "spi_context.h"
#include "spi_rtio.h"

#define FX3_SPI_CONFIG        0x000U
#define FX3_SPI_STATUS        0x004U
#define FX3_SPI_INTR          0x008U
#define FX3_SPI_INTR_MASK     0x00CU
#define FX3_SPI_EGRESS_DATA   0x010U
#define FX3_SPI_INGRESS_DATA  0x014U
#define FX3_SPI_SOCKET        0x018U
#define FX3_SPI_RX_BYTE_COUNT 0x01CU
#define FX3_SPI_TX_BYTE_COUNT 0x020U
#define FX3_SPI_POWER         0x3F4U

/* SPI_CONFIG */
#define CFG_ENABLE    BIT(31)
#define CFG_TX_CLEAR  BIT(30)
#define CFG_RX_CLEAR  BIT(29)
#define CFG_DESELECT  BIT(23)
#define CFG_WL        GENMASK(22, 17)
#define CFG_SSPOL     BIT(16)
#define CFG_LAG       GENMASK(15, 14)
#define CFG_LEAD      GENMASK(13, 12)
#define CFG_CPHA      BIT(11)
#define CFG_CPOL      BIT(10)
#define CFG_SSNCTRL   GENMASK(9, 8)
#define CFG_LOOPBACK  BIT(5)
#define CFG_SSN_BIT   BIT(4)
#define CFG_ENDIAN    BIT(3)
#define CFG_DMA_MODE  BIT(2)
#define CFG_TX_ENABLE BIT(1)
#define CFG_RX_ENABLE BIT(0)

/* SPI_STATUS, SPI_INTR and SPI_INTR_MASK */
#define ST_BUSY     BIT(28)
#define ST_ERROR    BIT(6)
#define ST_TX_SPACE BIT(4)
#define ST_TX_DONE  BIT(3)
#define ST_RX_DATA  BIT(1)
#define ST_RX_DONE  BIT(0)

#define POWER_RESETN BIT(31)
#define POWER_ACTIVE BIT(0)

#define FX3_SPI_FIFO_DEPTH 4U
#define FX3_SPI_CORE_RATIO 2U
#define FX3_SPI_MAX_HZ     33000000U
#define FX3_SPI_WAIT_MS    10U
/* Largest DMA chunk: the largest DMA buffer (10.25.10), whole cache lines. */
#define FX3_SPI_DMA_MAX    0xFFE0U
#define FX3_SPI_ZEROS      256U

#define SPI_FX3_DMA DT_ANY_INST_HAS_PROP_STATUS_OKAY(dmas)

struct spi_fx3_config {
	uintptr_t base;
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
	const struct pinctrl_dev_config *pcfg;
	void (*irq_config)(void);
#if SPI_FX3_DMA
	const struct device *dma_dev; /* NULL: register mode */
	uint32_t dma_tx;              /* egress socket */
	uint32_t dma_rx;              /* ingress socket */
#endif
};

struct spi_fx3_data {
	struct spi_context ctx;
	uint32_t cfg;      /* SPI_CONFIG for the current spi_config, without ENABLE */
	uint32_t ssn_idle; /* SSN_BIT for an inactive native SSN */
	uint8_t dfs;       /* bytes per frame in the buffers */
	size_t to_send;    /* frames still to write to the TX FIFO */
	size_t to_recv;    /* frames still to read from the RX FIFO */
#if SPI_FX3_DMA
	bool dma;      /* the current transfer uses DMA */
	bool chunk_rx; /* the current chunk receives */
	size_t chunk;  /* bytes in the current chunk */
#endif
};

#if SPI_FX3_DMA
static uint8_t spi_fx3_zeros[FX3_SPI_ZEROS];
#endif

static inline uint32_t rd(const struct device *dev, uint32_t off)
{
	const struct spi_fx3_config *cfg = dev->config;

	return sys_read32(cfg->base + off);
}

static inline void wr(const struct device *dev, uint32_t off, uint32_t val)
{
	const struct spi_fx3_config *cfg = dev->config;

	sys_write32(val, cfg->base + off);
}

static void wait_idle(const struct device *dev)
{
	int64_t end = k_uptime_get() + FX3_SPI_WAIT_MS;

	while ((rd(dev, FX3_SPI_STATUS) & ST_BUSY) != 0U && k_uptime_get() <= end) {
	}
}

/* Disable the block and empty both FIFOs (10.21.1). */
static void disable_and_clear(const struct device *dev)
{
	struct spi_fx3_data *data = dev->data;
	uint32_t keep = rd(dev, FX3_SPI_CONFIG) & CFG_SSN_BIT;
	int64_t end;

	wr(dev, FX3_SPI_INTR_MASK, 0U);
	wr(dev, FX3_SPI_CONFIG, data->cfg | keep);
	wait_idle(dev);
	wr(dev, FX3_SPI_CONFIG, data->cfg | keep | CFG_TX_CLEAR | CFG_RX_CLEAR);
	end = k_uptime_get() + FX3_SPI_WAIT_MS;
	while (((rd(dev, FX3_SPI_STATUS) & ST_TX_DONE) == 0U ||
		(rd(dev, FX3_SPI_STATUS) & ST_RX_DATA) != 0U) &&
	       k_uptime_get() <= end) {
	}
	wr(dev, FX3_SPI_CONFIG, data->cfg | keep);
	wr(dev, FX3_SPI_INTR, ~0U);
}

/* Drive the native SSN (no-op with cs-gpios, where DESELECT is set). */
static void native_cs(const struct device *dev, bool on)
{
	struct spi_fx3_data *data = dev->data;
	uint32_t c = rd(dev, FX3_SPI_CONFIG) & ~CFG_SSN_BIT;

	wr(dev, FX3_SPI_CONFIG, c | (on ? (data->ssn_idle ^ CFG_SSN_BIT) : data->ssn_idle));
}

static int spi_fx3_configure(const struct device *dev, const struct spi_config *config)
{
	const struct spi_fx3_config *cfg = dev->config;
	struct spi_fx3_data *data = dev->data;
	uint32_t op = config->operation;
	uint32_t ws = SPI_WORD_SIZE_GET(op);
	uint32_t val;
	int ret;

	if (spi_context_configured(&data->ctx, config)) {
		return 0;
	}

	if (SPI_OP_MODE_GET(op) != SPI_OP_MODE_CONTROLLER) {
		LOG_ERR("only controller mode is supported");
		return -ENOTSUP;
	}
	if (IS_ENABLED(CONFIG_SPI_EXTENDED_MODES) && (op & SPI_LINES_MASK) != SPI_LINES_SINGLE) {
		return -ENOTSUP;
	}
	if ((op & SPI_HALF_DUPLEX) != 0U) {
		return -ENOTSUP;
	}
	/* 4-32 bit words (10.21.1); frames are stored in 1, 2 or 4 bytes. */
	if (ws < 4U || ws > 32U || (ws > 16U && ws < 25U)) {
		LOG_ERR("word size %u not supported", ws);
		return -ENOTSUP;
	}
	if (config->frequency == 0U) {
		return -EINVAL;
	}

	val = FIELD_PREP(CFG_WL, ws) | FIELD_PREP(CFG_LEAD, 1U) | FIELD_PREP(CFG_LAG, 1U) |
	      FIELD_PREP(CFG_SSNCTRL, 0U) | CFG_TX_ENABLE | CFG_RX_ENABLE;
	if ((op & SPI_MODE_CPOL) != 0U) {
		val |= CFG_CPOL;
	}
	if ((op & SPI_MODE_CPHA) != 0U) {
		val |= CFG_CPHA;
	}
	if ((op & SPI_MODE_LOOP) != 0U) {
		val |= CFG_LOOPBACK;
	}
	if ((op & SPI_TRANSFER_LSB) != 0U) {
		val |= CFG_ENDIAN;
	}
	if (spi_cs_is_gpio(config)) {
		val |= CFG_DESELECT;
	}

	/* Change settings only while disabled and idle. */
	wr(dev, FX3_SPI_CONFIG, rd(dev, FX3_SPI_CONFIG) & ~CFG_ENABLE);
	wait_idle(dev);

	ret = clock_control_set_rate(
		cfg->clock_dev, cfg->clock_subsys,
		(clock_control_subsys_rate_t)(uintptr_t)(FX3_SPI_CORE_RATIO *
							 MIN(config->frequency, FX3_SPI_MAX_HZ)));
	if (ret < 0) {
		LOG_ERR("frequency %u not supported", config->frequency);
		return ret;
	}

	/* SSN rests high for an active-low device, low for an active-high one. */
	data->ssn_idle = ((op & SPI_CS_ACTIVE_HIGH) != 0U) ? 0U : CFG_SSN_BIT;
	data->cfg = val;
	data->dfs = ws <= 8U ? 1U : (ws <= 16U ? 2U : 4U);
	wr(dev, FX3_SPI_CONFIG, val | data->ssn_idle);
	data->ctx.config = config;
	return 0;
}

/* Fill the TX FIFO and drain the RX FIFO; true when all frames are back. */
static bool pump(const struct device *dev)
{
	struct spi_fx3_data *data = dev->data;
	struct spi_context *ctx = &data->ctx;
	uint8_t dfs = data->dfs;

	for (;;) {
		uint32_t st = rd(dev, FX3_SPI_STATUS);
		bool moved = false;

		if ((st & ST_RX_DATA) != 0U && data->to_recv > 0U) {
			uint32_t w = rd(dev, FX3_SPI_INGRESS_DATA);

			if (spi_context_rx_buf_on(ctx)) {
				if (dfs == 1U) {
					*ctx->rx_buf = (uint8_t)w;
				} else if (dfs == 2U) {
					sys_put_le16((uint16_t)w, ctx->rx_buf);
				} else {
					sys_put_le32(w, ctx->rx_buf);
				}
			}
			spi_context_update_rx(ctx, dfs, 1U);
			data->to_recv--;
			moved = true;
		}

		/* Keep at most a FIFO's worth of frames in flight. */
		if ((st & ST_TX_SPACE) != 0U && data->to_send > 0U &&
		    data->to_recv - data->to_send < FX3_SPI_FIFO_DEPTH) {
			uint32_t w = 0U;

			if (spi_context_tx_buf_on(ctx)) {
				if (dfs == 1U) {
					w = *ctx->tx_buf;
				} else if (dfs == 2U) {
					w = sys_get_le16(ctx->tx_buf);
				} else {
					w = sys_get_le32(ctx->tx_buf);
				}
			}
			spi_context_update_tx(ctx, dfs, 1U);
			wr(dev, FX3_SPI_EGRESS_DATA, w);
			data->to_send--;
			moved = true;
		}

		if (data->to_recv == 0U) {
			return true;
		}
		if (!moved) {
			return false;
		}
	}
}

/* End of a transfer: stop the block and release SSN unless asked to hold it. */
static void stop(const struct device *dev, int status)
{
	struct spi_fx3_data *data = dev->data;
	struct spi_context *ctx = &data->ctx;

	wr(dev, FX3_SPI_INTR_MASK, 0U);
#if SPI_FX3_DMA
	if (data->dma) {
		const struct spi_fx3_config *cfg = dev->config;

		(void)dma_stop(cfg->dma_dev, cfg->dma_rx);
		(void)dma_stop(cfg->dma_dev, cfg->dma_tx);
		data->dma = false;
	}
#endif
	if (status != 0) {
		disable_and_clear(dev);
	} else {
		wait_idle(dev);
		wr(dev, FX3_SPI_CONFIG, rd(dev, FX3_SPI_CONFIG) & ~CFG_ENABLE);
	}
	if ((ctx->config->operation & SPI_HOLD_ON_CS) == 0U) {
		native_cs(dev, false);
	}
	spi_context_cs_control(ctx, false);
}

static void finish(const struct device *dev, int status)
{
	struct spi_fx3_data *data = dev->data;

	stop(dev, status);
	spi_context_complete(&data->ctx, dev, status);
}

#if SPI_FX3_DMA
/*
 * With the DCache, the DMA driver takes only receive blocks of whole cache
 * lines. Chunks end where any buffer ends and are at most FX3_SPI_DMA_MAX
 * or FX3_SPI_ZEROS bytes, both whole lines; so if every buffer length is a
 * whole number of lines and every receive buffer starts on a line, so does
 * every receive chunk. Otherwise the transfer runs in register mode.
 */
static bool bufs_dma_ok(const struct spi_buf_set *tx_bufs, const struct spi_buf_set *rx_bufs)
{
#ifdef CONFIG_DCACHE
	const size_t mask = CONFIG_DCACHE_LINE_SIZE - 1U;
	bool rx = false;

	for (size_t i = 0; rx_bufs != NULL && i < rx_bufs->count; i++) {
		const struct spi_buf *b = &rx_bufs->buffers[i];

		if ((((uintptr_t)b->buf | b->len) & mask) != 0U) {
			return false;
		}
		rx = rx || b->buf != NULL;
	}
	for (size_t i = 0; rx && tx_bufs != NULL && i < tx_bufs->count; i++) {
		if ((tx_bufs->buffers[i].len & mask) != 0U) {
			return false;
		}
	}
#else
	ARG_UNUSED(tx_bufs);
	ARG_UNUSED(rx_bufs);
#endif
	return true;
}

/* Queue the next chunk in DMA mode; false when there is none left. */
static int dma_chunk(const struct device *dev)
{
	const struct spi_fx3_config *cfg = dev->config;
	struct spi_fx3_data *data = dev->data;
	struct spi_context *ctx = &data->ctx;
	size_t len = spi_context_max_continuous_chunk(ctx);
	bool tx = spi_context_tx_buf_on(ctx);
	bool rx = spi_context_rx_buf_on(ctx);
	struct dma_block_config tblk = {0}, rblk = {0};
	struct dma_config tcfg = {
		.channel_direction = MEMORY_TO_PERIPHERAL,
		.block_count = 1,
		.head_block = &tblk,
	};
	struct dma_config rcfg = {
		.channel_direction = PERIPHERAL_TO_MEMORY,
		.block_count = 1,
		.head_block = &rblk,
	};
	int ret;

	if (len == 0U) {
		return 0;
	}
	len = MIN(len, tx ? FX3_SPI_DMA_MAX : FX3_SPI_ZEROS);
	data->chunk = len;
	data->chunk_rx = rx;

	/* Configure only while disabled (10.21.1); the clocks keep running. */
	uint32_t ssn = rd(dev, FX3_SPI_CONFIG) & CFG_SSN_BIT;
	uint32_t c = (data->cfg & ~CFG_RX_ENABLE) | ssn | CFG_DMA_MODE | (rx ? CFG_RX_ENABLE : 0U);

	wr(dev, FX3_SPI_CONFIG, c);
	wr(dev, FX3_SPI_SOCKET, (cfg->dma_rx << 8) | cfg->dma_tx);
	wr(dev, FX3_SPI_TX_BYTE_COUNT, len);
	wr(dev, FX3_SPI_RX_BYTE_COUNT, rx ? len : 0U);

	tblk.source_address = (uint32_t)(uintptr_t)(tx ? ctx->tx_buf : spi_fx3_zeros);
	tblk.block_size = len;
	ret = dma_config(cfg->dma_dev, cfg->dma_tx, &tcfg);
	if (ret == 0 && rx) {
		rblk.dest_address = (uint32_t)(uintptr_t)ctx->rx_buf;
		rblk.block_size = len;
		ret = dma_config(cfg->dma_dev, cfg->dma_rx, &rcfg);
		if (ret == 0) {
			ret = dma_start(cfg->dma_dev, cfg->dma_rx);
		}
	}
	if (ret == 0) {
		ret = dma_start(cfg->dma_dev, cfg->dma_tx);
	}
	if (ret < 0) {
		return ret;
	}

	wr(dev, FX3_SPI_INTR, ~0U);
	wr(dev, FX3_SPI_INTR_MASK, (rx ? ST_RX_DONE : ST_TX_DONE) | ST_ERROR);
	wr(dev, FX3_SPI_CONFIG, c | CFG_ENABLE);
	return 1;
}

/* End of a DMA chunk: move on to the next one, or finish. */
static void dma_chunk_done(const struct device *dev)
{
	const struct spi_fx3_config *cfg = dev->config;
	struct spi_fx3_data *data = dev->data;
	struct spi_context *ctx = &data->ctx;
	uint32_t ssn = rd(dev, FX3_SPI_CONFIG) & CFG_SSN_BIT;

	wr(dev, FX3_SPI_INTR_MASK, 0U);
	wait_idle(dev);
	if (data->chunk_rx) {
		(void)dma_stop(cfg->dma_dev, cfg->dma_rx); /* wraps the last buffer up */
	}
	(void)dma_stop(cfg->dma_dev, cfg->dma_tx);
	wr(dev, FX3_SPI_CONFIG, (rd(dev, FX3_SPI_CONFIG) & ~CFG_ENABLE));
	wait_idle(dev);

	spi_context_update_tx(ctx, 1U, data->chunk);
	spi_context_update_rx(ctx, 1U, data->chunk);

	int ret = dma_chunk(dev);

	if (ret <= 0) {
		/* Done or failed: back to the register-mode configuration. */
		wr(dev, FX3_SPI_CONFIG, data->cfg | ssn);
		data->dma = false;
		finish(dev, ret);
	}
}
#endif /* SPI_FX3_DMA */

static void spi_fx3_isr(const struct device *dev)
{
	/* Acknowledge first, so an edge during servicing is not lost. */
	uint32_t intr = rd(dev, FX3_SPI_INTR);

	wr(dev, FX3_SPI_INTR, intr);

#if SPI_FX3_DMA
	struct spi_fx3_data *data = dev->data;

	if (data->dma) {
		if ((rd(dev, FX3_SPI_STATUS) & ST_ERROR) != 0U) {
			LOG_ERR("error, status 0x%08x", rd(dev, FX3_SPI_STATUS));
			finish(dev, -EIO);
		} else if ((intr & (data->chunk_rx ? ST_RX_DONE : ST_TX_DONE)) != 0U) {
			dma_chunk_done(dev);
		}
		return;
	}
#endif

	if ((rd(dev, FX3_SPI_STATUS) & ST_ERROR) != 0U) {
		LOG_ERR("error, status 0x%08x", rd(dev, FX3_SPI_STATUS));
		finish(dev, -EIO);
	} else if (pump(dev)) {
		finish(dev, 0);
	}
}

static int transceive(const struct device *dev, const struct spi_config *config,
		      const struct spi_buf_set *tx_bufs, const struct spi_buf_set *rx_bufs,
		      bool asynchronous, spi_callback_t cb, void *userdata)
{
	struct spi_fx3_data *data = dev->data;
	struct spi_context *ctx = &data->ctx;
	int ret;

	spi_context_lock(ctx, asynchronous, cb, userdata, config);

	ret = spi_fx3_configure(dev, config);
	if (ret < 0) {
		goto out;
	}

	spi_context_buffers_setup(ctx, tx_bufs, rx_bufs, data->dfs);
	data->to_send =
		MAX(spi_context_total_tx_len(ctx), spi_context_total_rx_len(ctx)) / data->dfs;
	data->to_recv = data->to_send;
	if (data->to_send == 0U) {
		spi_context_complete(ctx, dev, 0);
		ret = spi_context_wait_for_completion(ctx);
		goto out;
	}

	spi_context_cs_control(ctx, true);
	native_cs(dev, true);

	unsigned int key;

#if SPI_FX3_DMA
	const struct spi_fx3_config *cfg = dev->config;

	if (cfg->dma_dev != NULL && SPI_WORD_SIZE_GET(config->operation) == 8U &&
	    bufs_dma_ok(tx_bufs, rx_bufs)) {
		key = irq_lock();
		data->dma = true;
		ret = dma_chunk(dev);
		if (ret <= 0) {
			wr(dev, FX3_SPI_CONFIG,
			   data->cfg | (rd(dev, FX3_SPI_CONFIG) & CFG_SSN_BIT));
			finish(dev, ret);
		}
		irq_unlock(key);
		goto wait;
	}
#endif

	wr(dev, FX3_SPI_INTR, ~0U);
	wr(dev, FX3_SPI_CONFIG, rd(dev, FX3_SPI_CONFIG) | CFG_ENABLE);

	key = irq_lock();

	wr(dev, FX3_SPI_INTR_MASK, ST_RX_DATA | ST_ERROR);
	if (pump(dev)) {
		finish(dev, 0);
	}
	irq_unlock(key);

#if SPI_FX3_DMA
wait:
#endif
	ret = spi_context_wait_for_completion(ctx);
	if (ret < 0 && !asynchronous) {
		/* Timed out: stop the transfer; drop a completion that raced in. */
		key = irq_lock();
		stop(dev, ret);
		k_sem_reset(&ctx->sync);
		irq_unlock(key);
	}

out:
	spi_context_release(ctx, ret);
	return ret;
}

static int spi_fx3_transceive(const struct device *dev, const struct spi_config *config,
			      const struct spi_buf_set *tx_bufs, const struct spi_buf_set *rx_bufs)
{
	return transceive(dev, config, tx_bufs, rx_bufs, false, NULL, NULL);
}

#ifdef CONFIG_SPI_ASYNC
static int spi_fx3_transceive_async(const struct device *dev, const struct spi_config *config,
				    const struct spi_buf_set *tx_bufs,
				    const struct spi_buf_set *rx_bufs, spi_callback_t cb,
				    void *userdata)
{
	return transceive(dev, config, tx_bufs, rx_bufs, true, cb, userdata);
}
#endif

static int spi_fx3_release(const struct device *dev, const struct spi_config *config)
{
	struct spi_fx3_data *data = dev->data;

	ARG_UNUSED(config);

	native_cs(dev, false);
	spi_context_unlock_unconditionally(&data->ctx);
	return 0;
}

static DEVICE_API(spi, spi_fx3_api) = {
	.transceive = spi_fx3_transceive,
#ifdef CONFIG_SPI_ASYNC
	.transceive_async = spi_fx3_transceive_async,
#endif
#ifdef CONFIG_SPI_RTIO
	.iodev_submit = spi_rtio_iodev_default_submit,
#endif
	.release = spi_fx3_release,
};

static int spi_fx3_init(const struct device *dev)
{
	const struct spi_fx3_config *cfg = dev->config;
	struct spi_fx3_data *data = dev->data;
	int ret;

	if (!device_is_ready(cfg->clock_dev)) {
		return -ENODEV;
	}

	/* A rate must be set before the clock is enabled (divide by 1 is illegal). */
	ret = clock_control_set_rate(
		cfg->clock_dev, cfg->clock_subsys,
		(clock_control_subsys_rate_t)(uintptr_t)(FX3_SPI_CORE_RATIO * 1000000U));
	if (ret < 0) {
		return ret;
	}
	ret = clock_control_on(cfg->clock_dev, cfg->clock_subsys);
	if (ret < 0) {
		return ret;
	}

	/* Hold the block in reset for at least 10 us, then release it. */
	wr(dev, FX3_SPI_POWER, 0U);
	k_busy_wait(10);
	wr(dev, FX3_SPI_POWER, POWER_RESETN);
	while ((rd(dev, FX3_SPI_POWER) & POWER_ACTIVE) == 0U) {
	}

	/* Start with SSN inactive (active low, the default), then hand over the pins. */
	data->ssn_idle = CFG_SSN_BIT;
	data->cfg = FIELD_PREP(CFG_WL, 8U) | FIELD_PREP(CFG_LEAD, 1U) | FIELD_PREP(CFG_LAG, 1U);
	wr(dev, FX3_SPI_CONFIG, data->cfg | data->ssn_idle);
	if (cfg->pcfg != NULL) {
		ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
		if (ret < 0) {
			return ret;
		}
	}
	wr(dev, FX3_SPI_INTR_MASK, 0U);
	wr(dev, FX3_SPI_INTR, ~0U);
	cfg->irq_config();

	ret = spi_context_cs_configure_all(&data->ctx);
	if (ret < 0) {
		return ret;
	}
	spi_context_unlock_unconditionally(&data->ctx);
	return 0;
}

#define SPI_FX3_PINCTRL_DEFINE(n)                                                                  \
	IF_ENABLED(DT_INST_PINCTRL_HAS_IDX(n, 0), (PINCTRL_DT_INST_DEFINE(n);))
#define SPI_FX3_PINCTRL_GET(n)                                                                     \
	COND_CODE_1(DT_INST_PINCTRL_HAS_IDX(n, 0), (PINCTRL_DT_INST_DEV_CONFIG_GET(n)), (NULL))

#define SPI_FX3_DMA_CFG(n)                                                                         \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(n, dmas),                                                \
		    (.dma_dev = DEVICE_DT_GET(DT_INST_DMAS_CTLR_BY_NAME(n, tx)),                   \
		     .dma_tx = DT_INST_DMAS_CELL_BY_NAME(n, tx, channel),                          \
		     .dma_rx = DT_INST_DMAS_CELL_BY_NAME(n, rx, channel),),                        \
		    (.dma_dev = NULL,))

/* clang-format off */
#define SPI_FX3_INIT(n)                                                                            \
	SPI_FX3_PINCTRL_DEFINE(n)                                                                  \
	static void spi_fx3_irq_config_##n(void)                                                   \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), spi_fx3_isr,                \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
	static const struct spi_fx3_config spi_fx3_config_##n = {                                  \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_subsys = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, id),                \
		.pcfg = SPI_FX3_PINCTRL_GET(n),                                                    \
		.irq_config = spi_fx3_irq_config_##n,                                              \
		IF_ENABLED(SPI_FX3_DMA, (SPI_FX3_DMA_CFG(n)))                                      \
	};                                                                                         \
	static struct spi_fx3_data spi_fx3_data_##n = {                                            \
		SPI_CONTEXT_INIT_LOCK(spi_fx3_data_##n, ctx),                                      \
		SPI_CONTEXT_INIT_SYNC(spi_fx3_data_##n, ctx),                                      \
		SPI_CONTEXT_CS_GPIOS_INITIALIZE(DT_DRV_INST(n), ctx)};                             \
	SPI_DEVICE_DT_INST_DEFINE(n, spi_fx3_init, NULL, &spi_fx3_data_##n, &spi_fx3_config_##n,   \
				  POST_KERNEL, CONFIG_SPI_INIT_PRIORITY, &spi_fx3_api);
/* clang-format on */

DT_INST_FOREACH_STATUS_OKAY(SPI_FX3_INIT)
