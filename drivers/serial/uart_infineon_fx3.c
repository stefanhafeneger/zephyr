/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon EZ-USB FX3 UART (LPP block): polling, interrupt-driven and (with
 * dmas in the devicetree) asynchronous API, runtime configuration.
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F):
 * - 8.7.1: core clock first, then release the block reset and wait for
 *   ACTIVE, then ENABLE. The core clock is 16x the baud rate (8.7.1; the
 *   description of GCTL_UART_CORE_CLK in 10.4.18 says 8x, but the SDK's
 *   CyU3PUartSetClock also uses 16x). It comes from the clock controller.
 * - 8.7.3: 4-byte TX and RX FIFOs.
 * - 10.20.1 UART_CONFIG: change the configuration only with ENABLE = 0, and
 *   only after UART_STATUS.BUSY has cleared (10.20.2).
 * - 10.20.3 UART_INTR: set when the matching UART_STATUS bit asserts, cleared
 *   by writing 1. These are edges, not levels: enabling the TX interrupt while
 *   the FIFO already has room raises nothing, so irq_tx_enable() runs the
 *   callback once itself, as the PL011 driver does. After that, TX_SPACE
 *   (FIFO was full and has room) or TX_DONE (FIFO and shifter empty) follows
 *   every fill.
 * RX_POLL = 7 and writing ENABLE last follow the SDK's CyU3PUartSetConfig.
 *
 * Asynchronous API (8.7.3.1, 10.20.1 DMA_MODE, 10.20.7-9): DMA_MODE switches
 * both directions to the DMA sockets, so the first uart_tx() or
 * uart_rx_enable() moves the UART to DMA mode for good. From then on
 * poll_out() queues each character as a one-byte block on the transmit
 * channel (behind any uart_tx() block), and poll_in() returns no data.
 * - TX: one DMA block per uart_tx(). UART_TX_BYTE_COUNT counts down from
 *   0xFFFFFFFE (a finite count decrements, 10.20.9), which gives the bytes
 *   sent for TX_ABORTED, read once the UART's FIFO has gone out. The
 *   timeout argument is not supported.
 * - RX: the receive channel's socket fills the buffer in 16-byte units, so
 *   only the largest multiple of 16 bytes of each buffer is used (at least
 *   16 bytes are required). UART_RX_BYTE_COUNT also counts down; a timer
 *   ticking at the receive timeout compares it with the bytes reported, and
 *   once the line has been idle for a tick it stops the channel (which wraps
 *   the partly filled buffer up, see the DMA driver), reports the data and
 *   restarts the channel on the rest of the buffer, rounded down to 16
 *   bytes.
 * - RX with CONFIG_DCACHE: the DMA driver takes only receive blocks of whole
 *   cache lines, so receive buffers must start on a cache line
 *   (CONFIG_DCACHE_LINE_SIZE; uart_rx_enable() and uart_rx_buf_rsp() return
 *   -EINVAL otherwise), the unit is a cache line instead of 16 bytes, and
 *   after a receive timeout the channel restarts at the next cache line,
 *   leaving up to a line minus one byte of the buffer unused.
 */

#define DT_DRV_COMPAT infineon_fx3_uart

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/irq.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#define FX3_UART_CONFIG        0x000U
#define FX3_UART_STATUS        0x004U
#define FX3_UART_INTR          0x008U
#define FX3_UART_INTR_MASK     0x00CU
#define FX3_UART_EGRESS_DATA   0x010U
#define FX3_UART_INGRESS_DATA  0x014U
#define FX3_UART_SOCKET        0x018U
#define FX3_UART_RX_BYTE_COUNT 0x01CU
#define FX3_UART_TX_BYTE_COUNT 0x020U
#define FX3_UART_POWER         0x3F4U

/* UART_CONFIG */
#define FX3_CFG_ENABLE        BIT(31)
#define FX3_CFG_RX_POLL       GENMASK(19, 16)
#define FX3_CFG_DMA_MODE      BIT(10)
#define FX3_CFG_STOP_BITS     GENMASK(9, 8)
#define FX3_CFG_TX_STICKY_BIT BIT(6)
#define FX3_CFG_PARITY_STICKY BIT(5)
#define FX3_CFG_PARITY_ODD    BIT(4)
#define FX3_CFG_PARITY        BIT(3)
#define FX3_CFG_TX_ENABLE     BIT(1)
#define FX3_CFG_RX_ENABLE     BIT(0)

/* UART_STATUS, UART_INTR and UART_INTR_MASK share these bits. */
#define FX3_ST_BUSY     BIT(28)
#define FX3_ST_ERROR    BIT(9)
#define FX3_ST_TX_SPACE BIT(4)
#define FX3_ST_TX_DONE  BIT(3)
#define FX3_ST_RX_DATA  BIT(1)

#define FX3_POWER_RESETN BIT(31)
#define FX3_POWER_ACTIVE BIT(0)

#define FX3_RX_POLL_DEFAULT 7U
#define FX3_OVERSAMPLING    16U
#define FX3_TX_IRQS         (FX3_ST_TX_SPACE | FX3_ST_TX_DONE)
#define FX3_COUNT_START     0xFFFFFFFEU /* finite, so that it decrements */
#define FX3_DMA_UNIT        16U
#define FX3_DMA_MAX         0xFFF0U
#define FX3_POLL_WAIT_US    10000U
#define FX3_BUSY_WAIT_US    2000U

struct uart_fx3_config {
	uintptr_t base;
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
	const struct pinctrl_dev_config *pcfg;
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	void (*irq_config)(const struct device *dev);
#endif
#ifdef CONFIG_UART_ASYNC_API
	const struct device *dma_dev; /* NULL: no asynchronous API */
	uint32_t dma_tx;
	uint32_t dma_rx;
#endif
};

#ifdef CONFIG_UART_ASYNC_API
struct uart_fx3_async {
	const struct device *dev;
	uart_callback_t cb;
	void *user_data;
	bool dma_mode;

	/* TX: blocks queued and completed on the channel, polled and uart_tx() alike. */
	bool tx_started;
	uint32_t tx_queued;
	uint32_t tx_done;
	bool tx_busy;
	uint32_t tx_seq; /* tx_done when the uart_tx() block has completed */
	uint32_t tx_ref; /* UART_TX_BYTE_COUNT plus the bytes queued before it */
	const uint8_t *tx_buf;
	size_t tx_len;
	uint8_t poll_ring[CONFIG_DMA_INFINEON_FX3_DESCRIPTORS];
	uint32_t poll_head;

	/* RX */
	bool rx_on;
	int32_t rx_timeout_us;
	uint8_t *rx_buf;
	size_t rx_len;     /* buffer length */
	size_t rx_off;     /* bytes reported */
	size_t rx_fill;    /* bytes in the buffer */
	size_t rx_blk_end; /* end of the DMA block in the buffer */
	uint8_t *rx_next;
	size_t rx_next_len;
	uint64_t rx_copied;   /* total_copied of the channel already accounted for */
	uint32_t rx_ref;      /* UART_RX_BYTE_COUNT at uart_rx_enable() */
	uint32_t rx_seen;     /* bytes the UART had received at the last tick */
	uint32_t rx_reported; /* bytes reported since uart_rx_enable() */
	struct k_timer rx_timer;
};
#endif

struct uart_fx3_data {
	struct uart_config cfg;
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	uart_irq_callback_user_data_t cb;
	void *cb_data;
#endif
#ifdef CONFIG_UART_ASYNC_API
	struct uart_fx3_async async;
#endif
};

static inline uint32_t reg_read(const struct device *dev, uint32_t off)
{
	const struct uart_fx3_config *cfg = dev->config;

	return sys_read32(cfg->base + off);
}

static inline void reg_write(const struct device *dev, uint32_t off, uint32_t val)
{
	const struct uart_fx3_config *cfg = dev->config;

	sys_write32(val, cfg->base + off);
}

static int uart_fx3_poll_in(const struct device *dev, unsigned char *c)
{
#ifdef CONFIG_UART_ASYNC_API
	struct uart_fx3_data *data = dev->data;

	if (data->async.dma_mode) {
		return -1; /* received data goes to the DMA channel */
	}
#endif
	if ((reg_read(dev, FX3_UART_STATUS) & FX3_ST_RX_DATA) == 0U) {
		return -1;
	}
	*c = (unsigned char)reg_read(dev, FX3_UART_INGRESS_DATA);
	return 0;
}

#ifdef CONFIG_UART_ASYNC_API
static void poll_out_dma(const struct device *dev, unsigned char c);
#endif

static void uart_fx3_poll_out(const struct device *dev, unsigned char c)
{
#ifdef CONFIG_UART_ASYNC_API
	struct uart_fx3_data *data = dev->data;

	if (data->async.dma_mode) {
		poll_out_dma(dev, c);
		return;
	}
#endif
	while ((reg_read(dev, FX3_UART_STATUS) & FX3_ST_TX_SPACE) == 0U) {
	}
	reg_write(dev, FX3_UART_EGRESS_DATA, c);
}

static int uart_fx3_err_check(const struct device *dev)
{
	if ((reg_read(dev, FX3_UART_STATUS) & FX3_ST_ERROR) == 0U) {
		return 0;
	}

	/* ERROR is sticky (10.20.2); ERROR_CODE tells which, the API only "an error". */
	reg_write(dev, FX3_UART_STATUS, FX3_ST_ERROR);
	return UART_ERROR_OVERRUN;
}

/* Program a configuration; the UART must be disabled and idle. */
static int uart_fx3_apply(const struct device *dev, const struct uart_config *c)
{
	const struct uart_fx3_config *cfg = dev->config;
	uint32_t val = FIELD_PREP(FX3_CFG_RX_POLL, FX3_RX_POLL_DEFAULT) | FX3_CFG_TX_ENABLE |
		       FX3_CFG_RX_ENABLE;
	int ret;

	if (c->data_bits != UART_CFG_DATA_BITS_8 || c->flow_ctrl != UART_CFG_FLOW_CTRL_NONE) {
		return -ENOTSUP;
	}

	switch (c->parity) {
	case UART_CFG_PARITY_NONE:
		break;
	case UART_CFG_PARITY_ODD:
		val |= FX3_CFG_PARITY | FX3_CFG_PARITY_ODD;
		break;
	case UART_CFG_PARITY_EVEN:
		val |= FX3_CFG_PARITY;
		break;
	case UART_CFG_PARITY_MARK:
		val |= FX3_CFG_PARITY | FX3_CFG_PARITY_STICKY | FX3_CFG_TX_STICKY_BIT;
		break;
	case UART_CFG_PARITY_SPACE:
		val |= FX3_CFG_PARITY | FX3_CFG_PARITY_STICKY;
		break;
	default:
		return -ENOTSUP;
	}

	switch (c->stop_bits) {
	case UART_CFG_STOP_BITS_1:
		val |= FIELD_PREP(FX3_CFG_STOP_BITS, 1U);
		break;
	case UART_CFG_STOP_BITS_2:
		/* Two stop bits only without parity (10.20.1). */
		if (c->parity != UART_CFG_PARITY_NONE) {
			return -ENOTSUP;
		}
		val |= FIELD_PREP(FX3_CFG_STOP_BITS, 2U);
		break;
	default:
		return -ENOTSUP;
	}

	if (c->baudrate == 0U) {
		return -EINVAL;
	}
	ret = clock_control_set_rate(
		cfg->clock_dev, cfg->clock_subsys,
		(clock_control_subsys_rate_t)(uintptr_t)(FX3_OVERSAMPLING * c->baudrate));
	if (ret < 0) {
		return ret;
	}

#ifdef CONFIG_UART_ASYNC_API
	if (((struct uart_fx3_data *)dev->data)->async.dma_mode) {
		val |= FX3_CFG_DMA_MODE;
	}
#endif
	reg_write(dev, FX3_UART_CONFIG, val);
	reg_write(dev, FX3_UART_CONFIG, val | FX3_CFG_ENABLE);
	return 0;
}

#ifdef CONFIG_UART_USE_RUNTIME_CONFIGURE
static int uart_fx3_configure(const struct device *dev, const struct uart_config *c)
{
	struct uart_fx3_data *data = dev->data;
	uint32_t old = reg_read(dev, FX3_UART_CONFIG);
	int ret;

	reg_write(dev, FX3_UART_CONFIG, old & ~FX3_CFG_ENABLE);
	while ((reg_read(dev, FX3_UART_STATUS) & FX3_ST_BUSY) != 0U) {
	}

	ret = uart_fx3_apply(dev, c);
	if (ret < 0) {
		/* Keep the previous configuration. */
		(void)uart_fx3_apply(dev, &data->cfg);
		return ret;
	}
	data->cfg = *c;
	return 0;
}

static int uart_fx3_config_get(const struct device *dev, struct uart_config *c)
{
	struct uart_fx3_data *data = dev->data;

	*c = data->cfg;
	return 0;
}
#endif /* CONFIG_UART_USE_RUNTIME_CONFIGURE */

#ifdef CONFIG_UART_ASYNC_API
static void async_evt(const struct device *dev, struct uart_event *evt)
{
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;

	if (a->cb != NULL) {
		a->cb(dev, evt, a->user_data);
	}
}

/* Wait up to FX3_BUSY_WAIT_US for UART_STATUS.BUSY to clear. */
static void wait_not_busy(const struct device *dev)
{
	for (uint32_t t = 0U; t < FX3_BUSY_WAIT_US; t++) {
		if ((reg_read(dev, FX3_UART_STATUS) & FX3_ST_BUSY) == 0U) {
			return;
		}
		k_busy_wait(1);
	}
}

/* Switch the UART to DMA mode (both directions), once. IRQs locked. */
static void enter_dma_mode(const struct device *dev)
{
	const struct uart_fx3_config *cfg = dev->config;
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;
	uint32_t c = reg_read(dev, FX3_UART_CONFIG);

	if (a->dma_mode) {
		return;
	}
	/*
	 * Let register-mode output drain, then reconfigure while disabled.
	 * BUSY can stay set (10.20.2 says it may remain asserted after the block
	 * is suspended; with LOOP_BACK it never clears), so the waits are bounded.
	 */
	wait_not_busy(dev);
	reg_write(dev, FX3_UART_CONFIG, c & ~FX3_CFG_ENABLE);
	wait_not_busy(dev);
	reg_write(dev, FX3_UART_SOCKET, (cfg->dma_rx << 8) | cfg->dma_tx);
	reg_write(dev, FX3_UART_TX_BYTE_COUNT, FX3_COUNT_START);
	reg_write(dev, FX3_UART_RX_BYTE_COUNT, FX3_COUNT_START);
	c = (c & ~FX3_CFG_ENABLE) | FX3_CFG_DMA_MODE;
	reg_write(dev, FX3_UART_CONFIG, c);
	reg_write(dev, FX3_UART_CONFIG, c | FX3_CFG_ENABLE);
	a->dma_mode = true;
}

static void tx_dma_cb(const struct device *dma, void *user_data, uint32_t ch, int status);

/* Queue one block on the transmit channel. IRQs locked; the caller checked room. */
static int tx_queue(const struct device *dev, const uint8_t *buf, size_t len)
{
	const struct uart_fx3_config *cfg = dev->config;
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;
	int ret;

	if (a->tx_started) {
		ret = dma_reload(cfg->dma_dev, cfg->dma_tx, (uint32_t)(uintptr_t)buf, 0U, len);
	} else {
		struct dma_block_config blk = {
			.source_address = (uint32_t)(uintptr_t)buf,
			.block_size = len,
		};
		struct dma_config dcfg = {
			.channel_direction = MEMORY_TO_PERIPHERAL,
			.complete_callback_en = 1,
			.block_count = 1,
			.head_block = &blk,
			.dma_callback = tx_dma_cb,
			.user_data = (void *)dev,
		};

		ret = dma_config(cfg->dma_dev, cfg->dma_tx, &dcfg);
		if (ret == 0) {
			ret = dma_start(cfg->dma_dev, cfg->dma_tx);
		}
		a->tx_started = ret == 0;
	}
	if (ret == 0) {
		a->tx_queued++;
	}
	return ret;
}

static bool tx_room(const struct uart_fx3_async *a)
{
	return a->tx_queued - a->tx_done < CONFIG_DMA_INFINEON_FX3_DESCRIPTORS;
}

static void poll_out_dma(const struct device *dev, unsigned char c)
{
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;

	/* Wait for room (the DMA interrupt frees it); drop the character after 10 ms. */
	for (uint32_t t = 0U; t < FX3_POLL_WAIT_US; t++) {
		unsigned int key = irq_lock();

		if (tx_room(a)) {
			uint8_t *slot = &a->poll_ring[a->poll_head++ % ARRAY_SIZE(a->poll_ring)];

			*slot = c;
			(void)tx_queue(dev, slot, 1U);
			irq_unlock(key);
			return;
		}
		irq_unlock(key);
		k_busy_wait(1);
	}
}

static void tx_dma_cb(const struct device *dma, void *user_data, uint32_t ch, int status)
{
	const struct device *dev = user_data;
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;

	ARG_UNUSED(dma);
	ARG_UNUSED(ch);

	if (status < 0) {
		return;
	}
	a->tx_done++;
	if (a->tx_busy && a->tx_done == a->tx_seq) {
		struct uart_event evt = {
			.type = UART_TX_DONE,
			.data.tx = {.buf = a->tx_buf, .len = a->tx_len},
		};

		a->tx_busy = false;
		async_evt(dev, &evt);
	}
}

static int uart_fx3_callback_set(const struct device *dev, uart_callback_t callback,
				 void *user_data)
{
	const struct uart_fx3_config *cfg = dev->config;
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;

	if (cfg->dma_dev == NULL) {
		return -ENOTSUP;
	}
	a->cb = callback;
	a->user_data = user_data;
	return 0;
}

static int uart_fx3_tx(const struct device *dev, const uint8_t *buf, size_t len, int32_t timeout)
{
	const struct uart_fx3_config *cfg = dev->config;
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;

	ARG_UNUSED(timeout);

	if (cfg->dma_dev == NULL) {
		return -ENOTSUP;
	}
	if (buf == NULL || len == 0U || len > FX3_DMA_MAX) {
		return -EINVAL;
	}

	unsigned int key = irq_lock();
	int ret;

	if (a->tx_busy) {
		irq_unlock(key);
		return -EBUSY;
	}
	enter_dma_mode(dev);
	if (!tx_room(a)) {
		irq_unlock(key);
		return -EBUSY;
	}
	/* Bytes still queued before this block will also count down. */
	a->tx_ref = reg_read(dev, FX3_UART_TX_BYTE_COUNT) - (a->tx_queued - a->tx_done);
	a->tx_buf = buf;
	a->tx_len = len;
	ret = tx_queue(dev, buf, len);
	if (ret == 0) {
		a->tx_seq = a->tx_queued;
		a->tx_busy = true;
	}
	irq_unlock(key);
	return ret;
}

static int uart_fx3_tx_abort(const struct device *dev)
{
	const struct uart_fx3_config *cfg = dev->config;
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;

	if (cfg->dma_dev == NULL) {
		return -ENOTSUP;
	}

	unsigned int key = irq_lock();

	if (!a->tx_busy) {
		irq_unlock(key);
		return -EFAULT;
	}
	(void)dma_stop(cfg->dma_dev, cfg->dma_tx);
	/*
	 * TX_BYTE_COUNT lags the line by what the UART still holds (4-byte FIFO
	 * and shifter): let that go out first, about six character times.
	 */
	k_busy_wait(6U * 11U * 1000000U / ((struct uart_fx3_data *)dev->data)->cfg.baudrate);
	a->tx_started = false;
	a->tx_busy = false;
	a->tx_done = a->tx_queued; /* everything queued is dropped */

	int64_t sent = (int64_t)a->tx_ref - (int64_t)reg_read(dev, FX3_UART_TX_BYTE_COUNT);
	struct uart_event evt = {
		.type = UART_TX_ABORTED,
		.data.tx = {.buf = a->tx_buf, .len = (size_t)CLAMP(sent, 0, (int64_t)a->tx_len)},
	};

	async_evt(dev, &evt);
	irq_unlock(key);
	return 0;
}

/* Receive buffer alignment and block unit (see the notes at the top). */
#ifdef CONFIG_DCACHE
#define RX_ALIGN CONFIG_DCACHE_LINE_SIZE
#else
#define RX_ALIGN 1U
#endif
#define RX_UNIT MAX(FX3_DMA_UNIT, RX_ALIGN)

static size_t floor_unit(size_t len)
{
	return MIN(len, FX3_DMA_MAX) & ~(size_t)(RX_UNIT - 1U);
}

static bool rx_buf_ok(const uint8_t *buf, size_t len)
{
	return buf != NULL && ((uintptr_t)buf & (RX_ALIGN - 1U)) == 0U && floor_unit(len) != 0U;
}

static void rx_dma_cb(const struct device *dma, void *user_data, uint32_t ch, int status);

/* Start the receive channel on the free part of the buffer (and the next one). */
static int rx_start(const struct device *dev)
{
	const struct uart_fx3_config *cfg = dev->config;
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;
	struct dma_block_config blk[2] = {
		{
			.dest_address = (uint32_t)(uintptr_t)(a->rx_buf + a->rx_fill),
			.block_size = floor_unit(a->rx_len - a->rx_fill),
		},
		{
			.dest_address = (uint32_t)(uintptr_t)a->rx_next,
			.block_size = floor_unit(a->rx_next_len),
		},
	};
	struct dma_config dcfg = {
		.channel_direction = PERIPHERAL_TO_MEMORY,
		.complete_callback_en = 1,
		.block_count = a->rx_next != NULL ? 2 : 1,
		.head_block = &blk[0],
		.dma_callback = rx_dma_cb,
		.user_data = (void *)dev,
	};
	int ret;

	blk[0].next_block = &blk[1];
	a->rx_blk_end = a->rx_fill + blk[0].block_size;
	a->rx_copied = 0U;
	ret = dma_config(cfg->dma_dev, cfg->dma_rx, &dcfg);
	if (ret == 0) {
		ret = dma_start(cfg->dma_dev, cfg->dma_rx);
	}
	return ret;
}

static void rx_report(const struct device *dev)
{
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;

	if (a->rx_fill > a->rx_off) {
		struct uart_event evt = {
			.type = UART_RX_RDY,
			.data.rx = {.buf = a->rx_buf,
				    .offset = a->rx_off,
				    .len = a->rx_fill - a->rx_off},
		};

		a->rx_reported += a->rx_fill - a->rx_off;
		a->rx_off = a->rx_fill;
		async_evt(dev, &evt);
	}
}

static void rx_release(const struct device *dev, uint8_t *buf)
{
	struct uart_event evt = {.type = UART_RX_BUF_RELEASED, .data.rx_buf = {.buf = buf}};

	async_evt(dev, &evt);
}

static void rx_stop_all(const struct device *dev)
{
	const struct uart_fx3_config *cfg = dev->config;
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;
	struct uart_event evt = {.type = UART_RX_DISABLED};

	k_timer_stop(&a->rx_timer);
	(void)dma_stop(cfg->dma_dev, cfg->dma_rx);
	a->rx_on = false;
	async_evt(dev, &evt);
}

/* The current buffer has no usable room left: hand it back, go on with the next. */
static bool rx_next_buffer(const struct device *dev)
{
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;
	struct uart_event req = {.type = UART_RX_BUF_REQUEST};

	rx_report(dev);
	rx_release(dev, a->rx_buf);
	if (a->rx_next == NULL) {
		a->rx_buf = NULL;
		rx_stop_all(dev);
		return false;
	}
	a->rx_buf = a->rx_next;
	a->rx_len = a->rx_next_len;
	a->rx_next = NULL;
	a->rx_off = 0U;
	a->rx_fill = 0U;
	a->rx_blk_end = floor_unit(a->rx_len);
	async_evt(dev, &req);
	return true;
}

/* Account for the bytes the channel has written since the last call. IRQs locked. */
static void rx_account(const struct device *dev)
{
	const struct uart_fx3_config *cfg = dev->config;
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;
	struct dma_status st;

	if (dma_get_status(cfg->dma_dev, cfg->dma_rx, &st) < 0) {
		return;
	}
	uint64_t fresh = st.total_copied - a->rx_copied;

	a->rx_copied = st.total_copied;
	while (fresh > 0U && a->rx_on) {
		size_t take = MIN((uint64_t)(a->rx_blk_end - a->rx_fill), fresh);

		a->rx_fill += take;
		fresh -= take;
		if (a->rx_fill == a->rx_blk_end && !rx_next_buffer(dev)) {
			return;
		}
	}
}

static void rx_dma_cb(const struct device *dma, void *user_data, uint32_t ch, int status)
{
	const struct device *dev = user_data;
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;

	ARG_UNUSED(dma);
	ARG_UNUSED(ch);

	if (!a->rx_on) {
		return;
	}
	if (status < 0) {
		struct uart_event evt = {.type = UART_RX_STOPPED,
					 .data.rx_stop = {.reason = UART_ERROR_OVERRUN}};

		async_evt(dev, &evt);
		rx_stop_all(dev);
		return;
	}
	rx_account(dev);
}

/* Receive timeout tick: after a tick without new bytes, flush what has arrived. */
static void rx_timer_fn(struct k_timer *timer)
{
	struct uart_fx3_async *a = CONTAINER_OF(timer, struct uart_fx3_async, rx_timer);
	const struct device *dev = a->dev;
	const struct uart_fx3_config *cfg = dev->config;
	unsigned int key = irq_lock();
	uint32_t got = a->rx_ref - reg_read(dev, FX3_UART_RX_BYTE_COUNT);

	if (!a->rx_on || got != a->rx_seen) {
		a->rx_seen = got;
		irq_unlock(key);
		return;
	}
	if (got != a->rx_reported) {
		/* Wrap the partly filled block up, report it, go on behind it. */
		(void)dma_stop(cfg->dma_dev, cfg->dma_rx);
		rx_account(dev);
		if (a->rx_on) {
			rx_report(dev);
			/* Restart on a whole cache line (DCache); skip the rest of this one. */
			a->rx_fill = MIN(ROUND_UP(a->rx_fill, RX_ALIGN), a->rx_len);
			a->rx_off = a->rx_fill;
			if (floor_unit(a->rx_len - a->rx_fill) == 0U && !rx_next_buffer(dev)) {
				irq_unlock(key);
				return;
			}
			if (rx_start(dev) < 0) {
				rx_stop_all(dev);
			}
		}
	}
	irq_unlock(key);
}

static int uart_fx3_rx_enable(const struct device *dev, uint8_t *buf, size_t len, int32_t timeout)
{
	const struct uart_fx3_config *cfg = dev->config;
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;
	struct uart_event req = {.type = UART_RX_BUF_REQUEST};
	int ret;

	if (cfg->dma_dev == NULL) {
		return -ENOTSUP;
	}
	if (!rx_buf_ok(buf, len)) {
		return -EINVAL;
	}

	unsigned int key = irq_lock();

	if (a->rx_on) {
		irq_unlock(key);
		return -EBUSY;
	}
	enter_dma_mode(dev);
	a->rx_buf = buf;
	a->rx_len = len;
	a->rx_off = 0U;
	a->rx_fill = 0U;
	a->rx_next = NULL;
	a->rx_timeout_us = timeout;
	a->rx_ref = reg_read(dev, FX3_UART_RX_BYTE_COUNT);
	a->rx_seen = 0U;
	a->rx_reported = 0U;
	ret = rx_start(dev);
	if (ret < 0) {
		irq_unlock(key);
		return ret;
	}
	a->rx_on = true;
	if (timeout != SYS_FOREVER_US) {
		k_timeout_t t = K_USEC(MAX(timeout, 1));

		k_timer_start(&a->rx_timer, t, t);
	}
	async_evt(dev, &req);
	irq_unlock(key);
	return 0;
}

static int uart_fx3_rx_buf_rsp(const struct device *dev, uint8_t *buf, size_t len)
{
	const struct uart_fx3_config *cfg = dev->config;
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;
	int ret;

	if (cfg->dma_dev == NULL) {
		return -ENOTSUP;
	}
	if (!rx_buf_ok(buf, len)) {
		return -EINVAL;
	}

	unsigned int key = irq_lock();

	if (!a->rx_on) {
		irq_unlock(key);
		return -EACCES;
	}
	if (a->rx_next != NULL) {
		irq_unlock(key);
		return -EBUSY;
	}
	ret = dma_reload(cfg->dma_dev, cfg->dma_rx, 0U, (uint32_t)(uintptr_t)buf, floor_unit(len));
	if (ret == 0) {
		a->rx_next = buf;
		a->rx_next_len = len;
	}
	irq_unlock(key);
	return ret;
}

static int uart_fx3_rx_disable(const struct device *dev)
{
	const struct uart_fx3_config *cfg = dev->config;
	struct uart_fx3_async *a = &((struct uart_fx3_data *)dev->data)->async;

	if (cfg->dma_dev == NULL) {
		return -ENOTSUP;
	}

	unsigned int key = irq_lock();

	if (!a->rx_on) {
		irq_unlock(key);
		return -EFAULT;
	}
	k_timer_stop(&a->rx_timer);
	(void)dma_stop(cfg->dma_dev, cfg->dma_rx); /* wraps the partly filled block up */
	rx_account(dev);
	if (a->rx_on) {
		rx_report(dev);
		rx_release(dev, a->rx_buf);
		if (a->rx_next != NULL) {
			rx_release(dev, a->rx_next);
			a->rx_next = NULL;
		}
		a->rx_buf = NULL;
		rx_stop_all(dev);
	}
	irq_unlock(key);
	return 0;
}
#endif /* CONFIG_UART_ASYNC_API */

#ifdef CONFIG_UART_INTERRUPT_DRIVEN
static void mask_set(const struct device *dev, uint32_t bits, bool on)
{
	unsigned int key = irq_lock();
	uint32_t m = reg_read(dev, FX3_UART_INTR_MASK);

	reg_write(dev, FX3_UART_INTR_MASK, on ? (m | bits) : (m & ~bits));
	irq_unlock(key);
}

static int uart_fx3_fifo_fill(const struct device *dev, const uint8_t *buf, int len)
{
	int n = 0;

	while (n < len && (reg_read(dev, FX3_UART_STATUS) & FX3_ST_TX_SPACE) != 0U) {
		reg_write(dev, FX3_UART_EGRESS_DATA, buf[n++]);
	}
	return n;
}

static int uart_fx3_fifo_read(const struct device *dev, uint8_t *buf, const int size)
{
	int n = 0;

	while (n < size && (reg_read(dev, FX3_UART_STATUS) & FX3_ST_RX_DATA) != 0U) {
		buf[n++] = (uint8_t)reg_read(dev, FX3_UART_INGRESS_DATA);
	}
	return n;
}

static void uart_fx3_irq_tx_enable(const struct device *dev)
{
	struct uart_fx3_data *data = dev->data;

	mask_set(dev, FX3_TX_IRQS, true);

	/* No edge comes while the FIFO already has room: start the callback here. */
	if (data->cb != NULL && (reg_read(dev, FX3_UART_STATUS) & FX3_ST_TX_SPACE) != 0U) {
		unsigned int key = irq_lock();

		data->cb(dev, data->cb_data);
		irq_unlock(key);
	}
}

static void uart_fx3_irq_tx_disable(const struct device *dev)
{
	mask_set(dev, FX3_TX_IRQS, false);
}

static int uart_fx3_irq_tx_ready(const struct device *dev)
{
	return (reg_read(dev, FX3_UART_INTR_MASK) & FX3_TX_IRQS) != 0U &&
	       (reg_read(dev, FX3_UART_STATUS) & FX3_ST_TX_SPACE) != 0U;
}

static int uart_fx3_irq_tx_complete(const struct device *dev)
{
	uint32_t st = reg_read(dev, FX3_UART_STATUS);

	return (st & FX3_ST_BUSY) == 0U && (st & FX3_ST_TX_SPACE) != 0U;
}

static void uart_fx3_irq_rx_enable(const struct device *dev)
{
	mask_set(dev, FX3_ST_RX_DATA, true);
}

static void uart_fx3_irq_rx_disable(const struct device *dev)
{
	mask_set(dev, FX3_ST_RX_DATA, false);
}

static int uart_fx3_irq_rx_ready(const struct device *dev)
{
	return (reg_read(dev, FX3_UART_STATUS) & FX3_ST_RX_DATA) != 0U;
}

static void uart_fx3_irq_err_enable(const struct device *dev)
{
	mask_set(dev, FX3_ST_ERROR, true);
}

static void uart_fx3_irq_err_disable(const struct device *dev)
{
	mask_set(dev, FX3_ST_ERROR, false);
}

static int uart_fx3_irq_is_pending(const struct device *dev)
{
	uint32_t mask = reg_read(dev, FX3_UART_INTR_MASK);
	uint32_t st = reg_read(dev, FX3_UART_STATUS);

	return ((mask & FX3_ST_RX_DATA) != 0U && (st & FX3_ST_RX_DATA) != 0U) ||
	       ((mask & FX3_TX_IRQS) != 0U && (st & FX3_ST_TX_SPACE) != 0U) ||
	       ((mask & FX3_ST_ERROR) != 0U && (st & FX3_ST_ERROR) != 0U);
}

static void uart_fx3_irq_callback_set(const struct device *dev, uart_irq_callback_user_data_t cb,
				      void *cb_data)
{
	struct uart_fx3_data *data = dev->data;

	data->cb = cb;
	data->cb_data = cb_data;
}

static void uart_fx3_isr(const struct device *dev)
{
	struct uart_fx3_data *data = dev->data;

	/* Acknowledge first, so an edge during the callback is not lost. */
	reg_write(dev, FX3_UART_INTR, reg_read(dev, FX3_UART_INTR));

	if (data->cb != NULL) {
		data->cb(dev, data->cb_data);
	}
}
#endif /* CONFIG_UART_INTERRUPT_DRIVEN */

static int uart_fx3_init(const struct device *dev)
{
	const struct uart_fx3_config *cfg = dev->config;
	struct uart_fx3_data *data = dev->data;
	int ret;

	if (!device_is_ready(cfg->clock_dev)) {
		return -ENODEV;
	}

	ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}

	/* Set the rate before enabling the clock (a divider of 1 is illegal). */
	ret = clock_control_set_rate(
		cfg->clock_dev, cfg->clock_subsys,
		(clock_control_subsys_rate_t)(uintptr_t)(FX3_OVERSAMPLING * data->cfg.baudrate));
	if (ret < 0) {
		return ret;
	}
	ret = clock_control_on(cfg->clock_dev, cfg->clock_subsys);
	if (ret < 0) {
		return ret;
	}

	reg_write(dev, FX3_UART_POWER, FX3_POWER_RESETN);
	while ((reg_read(dev, FX3_UART_POWER) & FX3_POWER_ACTIVE) == 0U) {
	}

	ret = uart_fx3_apply(dev, &data->cfg);
	if (ret < 0) {
		return ret;
	}

#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	reg_write(dev, FX3_UART_INTR_MASK, 0U);
	reg_write(dev, FX3_UART_INTR, reg_read(dev, FX3_UART_INTR));
	cfg->irq_config(dev);
#endif
#ifdef CONFIG_UART_ASYNC_API
	data->async.dev = dev;
	k_timer_init(&data->async.rx_timer, rx_timer_fn, NULL);
#endif
	return 0;
}

static DEVICE_API(uart, uart_fx3_api) = {
	.poll_in = uart_fx3_poll_in,
	.poll_out = uart_fx3_poll_out,
	.err_check = uart_fx3_err_check,
#ifdef CONFIG_UART_USE_RUNTIME_CONFIGURE
	.configure = uart_fx3_configure,
	.config_get = uart_fx3_config_get,
#endif
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	.fifo_fill = uart_fx3_fifo_fill,
	.fifo_read = uart_fx3_fifo_read,
	.irq_tx_enable = uart_fx3_irq_tx_enable,
	.irq_tx_disable = uart_fx3_irq_tx_disable,
	.irq_tx_ready = uart_fx3_irq_tx_ready,
	.irq_tx_complete = uart_fx3_irq_tx_complete,
	.irq_rx_enable = uart_fx3_irq_rx_enable,
	.irq_rx_disable = uart_fx3_irq_rx_disable,
	.irq_rx_ready = uart_fx3_irq_rx_ready,
	.irq_err_enable = uart_fx3_irq_err_enable,
	.irq_err_disable = uart_fx3_irq_err_disable,
	.irq_is_pending = uart_fx3_irq_is_pending,
	.irq_callback_set = uart_fx3_irq_callback_set,
#endif
#ifdef CONFIG_UART_ASYNC_API
	.callback_set = uart_fx3_callback_set,
	.tx = uart_fx3_tx,
	.tx_abort = uart_fx3_tx_abort,
	.rx_enable = uart_fx3_rx_enable,
	.rx_buf_rsp = uart_fx3_rx_buf_rsp,
	.rx_disable = uart_fx3_rx_disable,
#endif
};

#ifdef CONFIG_UART_INTERRUPT_DRIVEN
#define UART_FX3_IRQ_CONFIG(n)                                                                     \
	static void uart_fx3_irq_config_##n(const struct device *dev)                              \
	{                                                                                          \
		ARG_UNUSED(dev);                                                                   \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), uart_fx3_isr,               \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}
#define UART_FX3_IRQ_CONFIG_INIT(n) .irq_config = uart_fx3_irq_config_##n,
#else
#define UART_FX3_IRQ_CONFIG(n)
#define UART_FX3_IRQ_CONFIG_INIT(n)
#endif

#ifdef CONFIG_UART_ASYNC_API
#define UART_FX3_DMA_INIT(n)                                                                       \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(n, dmas),                                                \
		    (.dma_dev = DEVICE_DT_GET(DT_INST_DMAS_CTLR_BY_NAME(n, tx)),                   \
		     .dma_tx = DT_INST_DMAS_CELL_BY_NAME(n, tx, channel),                          \
		     .dma_rx = DT_INST_DMAS_CELL_BY_NAME(n, rx, channel),),                        \
		    (.dma_dev = NULL,))
#else
#define UART_FX3_DMA_INIT(n)
#endif

#define UART_FX3_INIT(n)                                                                           \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	UART_FX3_IRQ_CONFIG(n)                                                                     \
	static const struct uart_fx3_config uart_fx3_config_##n = {                                \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_subsys = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, id),                \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		UART_FX3_IRQ_CONFIG_INIT(n) UART_FX3_DMA_INIT(n)};                                 \
	static struct uart_fx3_data uart_fx3_data_##n = {                                          \
		.cfg =                                                                             \
			{                                                                          \
				.baudrate = DT_INST_PROP(n, current_speed),                        \
				.parity = DT_INST_ENUM_IDX(n, parity),                             \
				.stop_bits =                                                       \
					DT_INST_ENUM_IDX_OR(n, stop_bits, UART_CFG_STOP_BITS_1),   \
				.data_bits =                                                       \
					DT_INST_ENUM_IDX_OR(n, data_bits, UART_CFG_DATA_BITS_8),   \
				.flow_ctrl = UART_CFG_FLOW_CTRL_NONE,                              \
			},                                                                         \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(n, uart_fx3_init, NULL, &uart_fx3_data_##n, &uart_fx3_config_##n,    \
			      PRE_KERNEL_1, CONFIG_SERIAL_INIT_PRIORITY, &uart_fx3_api);

DT_INST_FOREACH_STATUS_OKAY(UART_FX3_INIT)
