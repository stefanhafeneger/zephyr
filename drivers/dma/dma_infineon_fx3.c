/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon EZ-USB FX3 DMA adapters: the serial-peripheral (LPP) one and the
 * GPIF II (PIB) one.
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F), chapter 5 and
 * 10.25/10.26. A channel is one of the adapter's sockets (Table 5-2):
 * - LPP (infineon,fx3-dma): eight sockets with a fixed use and direction:
 *   0/1 I2S left/right, 2 I2C, 3 UART, 4 SPI (egress, memory to
 *   peripheral); 5 I2C, 6 UART, 7 SPI (ingress, peripheral to memory).
 * - PIB (infineon,fx3-pib-dma): 32 sockets, which a GPIF II thread reaches
 *   through GPIF_THREAD_CONFIG; 0-15 go either way, 16-31 are ingress only.
 *   The direction is the one dma_config() asks for.
 * Both adapters have the same socket registers (10.25), at their own base.
 *
 * Each channel owns a ring of CONFIG_DMA_INFINEON_FX3_DESCRIPTORS
 * descriptors.
 * - Egress (5.6.1.2): the CPU (IP 0x3F) is producer and the socket
 *   consumer. A block is queued by filling the next free descriptor, marking
 *   it occupied and sending the socket a produce event; the socket consumes
 *   it, writes the descriptor back as empty and raises CONSUME_EVENT, upon
 *   which the ISR retires every descriptor that reads back empty, in order.
 * - Ingress (5.6.1.1): the socket is producer and the CPU consumer. A block
 *   is queued as an empty descriptor plus a consume event; the socket fills
 *   it, writes it back occupied with its byte count and raises
 *   PRODUCE_EVENT, and the ISR retires every descriptor that reads back
 *   occupied. Descriptors not queued are kept occupied, so that the socket
 *   never fills them. The socket counts the buffer in 16-byte units: a block
 *   whose size is not a multiple of 16 relies on the peripheral to stop at
 *   its size (the LPP blocks' RX byte counts do so), or up to 15 bytes past
 *   it may be written. The LPP peripherals send no end of packet at the end
 *   of a byte count (10.21.8), so a partly filled last buffer is closed by
 *   dma_stop(), which wraps the socket up first (5.5.5.6, SCK_STATUS
 *   WRAPUP); dma_get_status() then gives the bytes received in
 *   total_copied.
 * When the ring runs dry the socket stalls on the next descriptor until the
 * next block is queued.
 *
 * dma_config() queues the block list; dma_reload() appends one block, also
 * while running. The peripheral (its clock, and with it the LPP or PIB
 * power domain) must be up before dma_start().
 *
 * With CONFIG_DCACHE the driver keeps the buffers coherent: an egress
 * block is cleaned when queued; an ingress block is invalidated when
 * queued and again when retired, before its callback. Invalidating is
 * destructive for anything else in the same cache line (see
 * sys_cache_data_invd_range()), so an ingress block must start on a cache
 * line and be a whole number of lines long, or it is refused with -EINVAL.
 */

#include <errno.h>
#include <zephyr/cache.h>
#include <zephyr/device.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <zephyr/logging/log.h>

#include <fx3_dma.h>

LOG_MODULE_REGISTER(dma_infineon_fx3, CONFIG_DMA_LOG_LEVEL);

#define MAX_SOCKETS    32U
#define WRAPUP_WAIT_US 100U
#define RING           CONFIG_DMA_INFINEON_FX3_DESCRIPTORS
#define DCACHE_BYTES   KB(8) /* the ARM926's data cache (TRM 001-76074, 1.4.1) */

struct fx3_dma_chan {
	uint16_t dscr[RING];
	uint32_t addr[RING];
	uint32_t len[RING];
	uint8_t head;  /* next slot to fill */
	uint8_t tail;  /* oldest queued slot */
	uint8_t count; /* queued slots */
	bool have_dscr;
	bool running;
	bool cb_each;
	bool ingress;
	uint64_t copied; /* bytes retired since dma_config() */
	dma_callback_t cb;
	void *user_data;
};

struct fx3_dma_config {
	uintptr_t base;
	uint8_t ip; /* IP number in the descriptors (Table 5-2) */
	uint8_t num_ch;
	uint32_t egress_mask;  /* sockets that can send (memory to peripheral) */
	uint32_t ingress_mask; /* sockets that can receive */
	void (*irq_config)(void);
};

struct fx3_dma_data {
	struct dma_context ctx; /* must be first */
	struct fx3_dma_chan *chan;
};

static inline bool ch_ok(const struct device *dev, uint32_t ch)
{
	return ch < ((const struct fx3_dma_config *)dev->config)->num_ch;
}

static inline uintptr_t sck_base(const struct device *dev, uint32_t ch)
{
	const struct fx3_dma_config *cfg = dev->config;

	return cfg->base + FX3_SCK_STRIDE * ch;
}

static inline uint32_t sck_rd(const struct device *dev, uint32_t ch, uint32_t reg)
{
	return sys_read32(sck_base(dev, ch) + reg);
}

/* Socket register writes start or steer transfers: descriptors first. */
static inline void sck_wr(const struct device *dev, uint32_t ch, uint32_t reg, uint32_t val)
{
	fx3_dma_sync_for_device();
	sys_write32(val, sck_base(dev, ch) + reg);
}

static int check_block(uint32_t addr, uint32_t size, bool ingress)
{
	if (addr == 0U || size == 0U || size > FX3_DMA_BUFFER_MAX) {
		return -EINVAL;
	}
#ifdef CONFIG_DCACHE
	if (ingress && ((addr | size) & (CONFIG_DCACHE_LINE_SIZE - 1U)) != 0U) {
		return -EINVAL;
	}
#else
	ARG_UNUSED(ingress);
#endif
	return 0;
}

/*
 * Drop an ingress buffer's lines. A range operation loops over every line of
 * the range, so from the cache's size on the whole cache is quicker, by far for
 * large buffers. It writes dirty lines back first: the buffer has none, as the
 * CPU does not write it while it is the socket's.
 */
static void buffer_invd(uint32_t addr, uint32_t size)
{
	if (size < DCACHE_BYTES) {
		(void)sys_cache_data_invd_range((void *)addr, size);
	} else {
		(void)sys_cache_data_flush_and_invd_all();
	}
}

/*
 * Hand a buffer to the fabric: write egress data back to memory; drop
 * ingress lines, so that no eviction can later overwrite what the socket
 * writes. Outside the IRQ lock: up to FX3_DMA_BUFFER_MAX bytes.
 */
static void buffer_to_device(uint32_t addr, uint32_t size, bool ingress)
{
	if (ingress) {
		buffer_invd(addr, size);
	} else if (size < DCACHE_BYTES) {
		(void)sys_cache_data_flush_range((void *)addr, size);
	} else {
		(void)sys_cache_data_flush_all();
	}
}

/* Fill the next free slot; the caller holds the IRQ lock and checked room. */
static uint16_t queue_block(struct fx3_dma_chan *c, uint32_t addr, uint32_t size)
{
	uint16_t n = c->dscr[c->head];
	struct fx3_dma_dscr *d = fx3_dma_dscr_get(n);

	d->buffer = addr;
	c->addr[c->head] = addr;
	if (c->ingress) {
		/* Empty, for the socket to fill. */
		d->size = FIELD_PREP(FX3_DMA_SIZE_BUFFER_SIZE, DIV_ROUND_UP(size, 16U));
	} else {
		d->size = FIELD_PREP(FX3_DMA_SIZE_BYTE_COUNT, size) |
			  FIELD_PREP(FX3_DMA_SIZE_BUFFER_SIZE, DIV_ROUND_UP(size, 16U)) |
			  FX3_DMA_SIZE_OCCUPIED;
	}
	c->len[c->head] = size;
	c->head = (c->head + 1U) % RING;
	c->count++;
	return n;
}

static int fx3_dma_configure(const struct device *dev, uint32_t ch, struct dma_config *cfg)
{
	const struct fx3_dma_config *dcfg = dev->config;
	struct fx3_dma_data *data = dev->data;
	struct fx3_dma_chan *c;
	struct dma_block_config *blk;
	int ret;

	if (!ch_ok(dev, ch) || cfg == NULL) {
		return -EINVAL;
	}
	bool ingress = cfg->channel_direction == PERIPHERAL_TO_MEMORY;

	if ((cfg->channel_direction != MEMORY_TO_PERIPHERAL && !ingress) ||
	    ((ingress ? dcfg->ingress_mask : dcfg->egress_mask) & BIT(ch)) == 0U) {
		return -ENOTSUP;
	}
	if (cfg->cyclic || cfg->block_count == 0U || cfg->block_count > RING ||
	    cfg->head_block == NULL) {
		return -EINVAL;
	}

	blk = cfg->head_block;
	for (uint32_t i = 0; i < cfg->block_count; i++) {
		if (blk == NULL) {
			return -EINVAL;
		}
		ret = check_block(ingress ? blk->dest_address : blk->source_address,
				  blk->block_size, ingress);
		if (ret < 0) {
			return ret;
		}
		blk = blk->next_block;
	}

	c = &data->chan[ch];
	if (c->running) {
		return -EBUSY;
	}

	if (!c->have_dscr) {
		for (uint32_t i = 0; i < RING; i++) {
			ret = fx3_dma_dscr_alloc(&c->dscr[i]);
			if (ret < 0) {
				while (i-- > 0U) {
					fx3_dma_dscr_free(c->dscr[i]);
				}
				return ret;
			}
		}
		c->have_dscr = true;
	}

	/*
	 * A ring of descriptors with nothing for the socket: empty for egress
	 * (consumed by socket ch, produced by the CPU), occupied for ingress
	 * (produced by socket ch, consumed by the CPU).
	 */
	for (uint32_t i = 0; i < RING; i++) {
		struct fx3_dma_dscr *d = fx3_dma_dscr_get(c->dscr[i]);
		uint16_t next = c->dscr[(i + 1U) % RING];

		d->buffer = 0U;
		if (ingress) {
			d->sync = FX3_DMA_SYNC_PROD(dcfg->ip, ch) |
				  FX3_DMA_SYNC_CONS(FX3_DMA_IP_CPU, 0U) | FX3_DMA_SYNC_EN_PROD_INT |
				  FX3_DMA_SYNC_EN_PROD_EVENT;
			d->size = FX3_DMA_SIZE_OCCUPIED;
		} else {
			d->sync = FX3_DMA_SYNC_PROD(FX3_DMA_IP_CPU, 0U) |
				  FX3_DMA_SYNC_CONS(dcfg->ip, ch) | FX3_DMA_SYNC_EN_CONS_INT |
				  FX3_DMA_SYNC_EN_CONS_EVENT;
			d->size = 0U;
		}
		d->chain = FX3_DMA_CHAIN(next, next);
	}

	c->head = 0U;
	c->tail = 0U;
	c->count = 0U;
	c->cb = cfg->dma_callback;
	c->user_data = cfg->user_data;
	c->cb_each = cfg->complete_callback_en;
	c->ingress = ingress;
	c->copied = 0U;

	blk = cfg->head_block;
	for (uint32_t i = 0; i < cfg->block_count; i++) {
		buffer_to_device(ingress ? blk->dest_address : blk->source_address, blk->block_size,
				 ingress);
		(void)queue_block(c, ingress ? blk->dest_address : blk->source_address,
				  blk->block_size);
		blk = blk->next_block;
	}

	return 0;
}

static int fx3_dma_start(const struct device *dev, uint32_t ch)
{
	struct fx3_dma_data *data = dev->data;
	struct fx3_dma_chan *c;
	int ret;

	if (!ch_ok(dev, ch) || !data->chan[ch].have_dscr) {
		return -EINVAL;
	}
	c = &data->chan[ch];
	if (c->running) {
		return 0;
	}

	/* 10.25: configure only while disabled, then enable. */
	ret = fx3_dma_sck_disable(sck_base(dev, ch));
	if (ret < 0) {
		return ret;
	}
	sck_wr(dev, ch, FX3_SCK_DSCR, c->dscr[c->tail]);
	sck_wr(dev, ch, FX3_SCK_SIZE, 0U); /* no transfer limit */
	sck_wr(dev, ch, FX3_SCK_COUNT, 0U);
	sck_wr(dev, ch, FX3_SCK_INTR, FX3_SCK_INTR_ALL);
	sck_wr(dev, ch, FX3_SCK_INTR_MASK,
	       (c->ingress ? FX3_SCK_INTR_PRODUCE_EVENT : FX3_SCK_INTR_CONSUME_EVENT) |
		       FX3_SCK_INTR_ERROR);

	unsigned int key = irq_lock();

	c->running = true;
	sck_wr(dev, ch, FX3_SCK_STATUS,
	       (FX3_SCK_STATUS_DEFAULT & ~FX3_SCK_STATUS_SUSP_TRANS) | FX3_SCK_STATUS_GO_ENABLE);
	irq_unlock(key);

	return 0;
}

/* Retire, in order, every queued block the socket has finished with. */
static uint32_t retire(struct fx3_dma_chan *c)
{
	uint32_t done = 0U;

	while (c->count > 0U) {
		uint32_t size = fx3_dma_dscr_size(c->dscr[c->tail]);
		bool occupied = (size & FX3_DMA_SIZE_OCCUPIED) != 0U;

		if (occupied != c->ingress) {
			break;
		}
		if (c->ingress) {
			/* Lines the CPU may have read meanwhile hold stale data. */
			buffer_invd(c->addr[c->tail], c->len[c->tail]);
		}
		c->copied +=
			c->ingress ? FIELD_GET(FX3_DMA_SIZE_BYTE_COUNT, size) : c->len[c->tail];
		c->tail = (c->tail + 1U) % RING;
		c->count--;
		done++;
	}
	return done;
}

/*
 * Close a partly filled ingress buffer (5.5.5.6): only while the socket is
 * active on a queued buffer; wait for the write-back, then retire it
 * (without callbacks: the caller is stopping the channel).
 */
static void wrap_up(const struct device *dev, uint32_t ch)
{
	struct fx3_dma_chan *c = &((struct fx3_dma_data *)dev->data)->chan[ch];
	uint32_t st = sck_rd(dev, ch, FX3_SCK_STATUS);

	if ((st & FX3_SCK_STATUS_ENABLED) == 0U || FIELD_GET(FX3_SCK_STATUS_STATE, st) != 2U ||
	    c->count == 0U) {
		(void)retire(c);
		return;
	}
	sck_wr(dev, ch, FX3_SCK_STATUS, st | FX3_SCK_STATUS_WRAPUP);
	for (uint32_t t = 0U; t < WRAPUP_WAIT_US; t++) {
		if ((fx3_dma_dscr_size(c->dscr[c->tail]) & FX3_DMA_SIZE_OCCUPIED) != 0U) {
			break;
		}
		k_busy_wait(1);
	}
	(void)retire(c);
}

static int fx3_dma_stop(const struct device *dev, uint32_t ch)
{
	struct fx3_dma_data *data = dev->data;
	struct fx3_dma_chan *c;
	int ret;

	if (!ch_ok(dev, ch)) {
		return -EINVAL;
	}
	c = &data->chan[ch];

	unsigned int key = irq_lock();
	bool was_running = c->running;

	c->running = false;
	irq_unlock(key);

	sck_wr(dev, ch, FX3_SCK_INTR_MASK, 0U);
	if (c->ingress && was_running) {
		wrap_up(dev, ch);
	}
	ret = fx3_dma_sck_disable(sck_base(dev, ch));
	sck_wr(dev, ch, FX3_SCK_INTR, FX3_SCK_INTR_ALL);

	key = irq_lock();
	c->head = 0U;
	c->tail = 0U;
	c->count = 0U;
	irq_unlock(key);

	return ret;
}

static int fx3_dma_reload(const struct device *dev, uint32_t ch, uint32_t src, uint32_t dst,
			  size_t size)
{
	struct fx3_dma_data *data = dev->data;
	struct fx3_dma_chan *c;
	int ret;

	if (!ch_ok(dev, ch) || !data->chan[ch].have_dscr) {
		return -EINVAL;
	}
	ret = check_block(data->chan[ch].ingress ? dst : src, size, data->chan[ch].ingress);
	if (ret < 0) {
		return ret;
	}
	c = &data->chan[ch];
	buffer_to_device(c->ingress ? dst : src, size, c->ingress);

	unsigned int key = irq_lock();

	if (c->count == RING) {
		irq_unlock(key);
		return -EBUSY;
	}

	uint16_t n = queue_block(c, c->ingress ? dst : src, size);

	if (c->running) {
		/* Egress: data to send (produce); ingress: room to fill (consume). */
		fx3_dma_sck_event(sck_base(dev, ch), n, !c->ingress);
	}
	irq_unlock(key);

	return 0;
}

static int fx3_dma_get_status(const struct device *dev, uint32_t ch, struct dma_status *st)
{
	struct fx3_dma_data *data = dev->data;
	struct fx3_dma_chan *c;

	if (!ch_ok(dev, ch) || st == NULL) {
		return -EINVAL;
	}
	c = &data->chan[ch];

	unsigned int key = irq_lock();

	*st = (struct dma_status){
		.busy = c->running && c->count > 0U,
		.dir = c->ingress ? PERIPHERAL_TO_MEMORY : MEMORY_TO_PERIPHERAL,
		.free = RING - c->count,
		.total_copied = c->copied,
	};
	for (uint32_t i = 0, s = c->tail; i < c->count; i++, s = (s + 1U) % RING) {
		st->pending_length += c->len[s];
	}
	irq_unlock(key);

	return 0;
}

static void service(const struct device *dev, uint32_t ch)
{
	struct fx3_dma_data *data = dev->data;
	struct fx3_dma_chan *c = &data->chan[ch];
	uint32_t intr = sck_rd(dev, ch, FX3_SCK_INTR) & sck_rd(dev, ch, FX3_SCK_INTR_MASK);
	uint32_t done;

	sck_wr(dev, ch, FX3_SCK_INTR, intr);

	if ((intr & FX3_SCK_INTR_ERROR) != 0U) {
		LOG_ERR("socket %u error, status 0x%08x", ch, sck_rd(dev, ch, FX3_SCK_STATUS));
		c->running = false;
		sck_wr(dev, ch, FX3_SCK_INTR_MASK, 0U);
		if (c->cb != NULL) {
			c->cb(dev, c->user_data, ch, -EIO);
		}
		return;
	}

	if (!c->running) {
		return;
	}
	done = retire(c);
	for (uint32_t i = 0U; c->cb_each && c->cb != NULL && i < done; i++) {
		c->cb(dev, c->user_data, ch, DMA_STATUS_COMPLETE);
	}
	if (!c->cb_each && done > 0U && c->count == 0U && c->cb != NULL) {
		c->cb(dev, c->user_data, ch, DMA_STATUS_COMPLETE);
	}
}

static void fx3_dma_isr(const struct device *dev)
{
	const struct fx3_dma_config *cfg = dev->config;
	uint32_t pending = sys_read32(cfg->base + FX3_DMA_GLOBAL_OFFSET + FX3_DMA_GLOBAL_SCK_INTR);

	for (uint32_t ch = 0; ch < cfg->num_ch; ch++) {
		if ((pending & BIT(ch)) != 0U) {
			service(dev, ch);
		}
	}
}

static int fx3_dma_get_attribute(const struct device *dev, uint32_t type, uint32_t *value)
{
	ARG_UNUSED(dev);

	switch (type) {
	case DMA_ATTR_BUFFER_ADDRESS_ALIGNMENT:
	case DMA_ATTR_BUFFER_SIZE_ALIGNMENT:
	case DMA_ATTR_COPY_ALIGNMENT:
		*value = 1U;
		return 0;
	case DMA_ATTR_MAX_BLOCK_COUNT:
		*value = RING;
		return 0;
	default:
		return -EINVAL;
	}
}

static DEVICE_API(dma, fx3_dma_api) = {
	.config = fx3_dma_configure,
	.start = fx3_dma_start,
	.stop = fx3_dma_stop,
	.reload = fx3_dma_reload,
	.get_status = fx3_dma_get_status,
	.get_attribute = fx3_dma_get_attribute,
};

static int fx3_dma_init(const struct device *dev)
{
	const struct fx3_dma_config *cfg = dev->config;

	/*
	 * The socket registers are in the LPP or PIB power domain, which comes
	 * up with the first peripheral clock or the GPIF driver; nothing is
	 * touched until dma_start().
	 */
	cfg->irq_config();
	return 0;
}

#define FX3_DMA_DEFINE(n, name, ip_, nch, egress, ingress)                                         \
	static void fx3_dma_irq_config_##name(void)                                                \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), fx3_dma_isr,                \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
	static const struct fx3_dma_config fx3_dma_config_##name = {                               \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.ip = (ip_),                                                                       \
		.num_ch = (nch),                                                                   \
		.egress_mask = (egress),                                                           \
		.ingress_mask = (ingress),                                                         \
		.irq_config = fx3_dma_irq_config_##name,                                           \
	};                                                                                         \
	BUILD_ASSERT(DT_INST_PROP(n, dma_channels) == (nch));                                      \
	BUILD_ASSERT((nch) <= MAX_SOCKETS);                                                        \
	static ATOMIC_DEFINE(fx3_dma_atomic_##name, (nch));                                        \
	static struct fx3_dma_chan fx3_dma_chan_##name[(nch)];                                     \
	static struct fx3_dma_data fx3_dma_data_##name = {                                         \
		.ctx =                                                                             \
			{                                                                          \
				.magic = DMA_MAGIC,                                                \
				.dma_channels = (nch),                                             \
				.atomic = fx3_dma_atomic_##name,                                   \
			},                                                                         \
		.chan = fx3_dma_chan_##name,                                                       \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(n, fx3_dma_init, NULL, &fx3_dma_data_##name, &fx3_dma_config_##name, \
			      PRE_KERNEL_1, CONFIG_DMA_INIT_PRIORITY, &fx3_dma_api);

/* LPP: sockets 0-4 egress, 5-7 ingress. */
#define DT_DRV_COMPAT infineon_fx3_dma
#define FX3_LPP_DMA_INIT(n)                                                                        \
	FX3_DMA_DEFINE(n, lpp_##n, FX3_DMA_IP_LPP, 8U, GENMASK(4, 0), GENMASK(7, 5))
DT_INST_FOREACH_STATUS_OKAY(FX3_LPP_DMA_INIT)
#undef DT_DRV_COMPAT

/* PIB: sockets 0-15 either way, 16-31 ingress only. */
#define DT_DRV_COMPAT infineon_fx3_pib_dma
#define FX3_PIB_DMA_INIT(n)                                                                        \
	FX3_DMA_DEFINE(n, pib_##n, FX3_DMA_IP_PIB, 32U, GENMASK(15, 0), GENMASK(31, 0))
DT_INST_FOREACH_STATUS_OKAY(FX3_PIB_DMA_INIT)
#undef DT_DRV_COMPAT
