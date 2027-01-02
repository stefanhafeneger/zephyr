/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon EZ-USB FX20 sensor interface port: Infineon's library sets up the
 * interface and its state machines, and this driver runs the DMA sockets. Each
 * socket in use follows a ring of descriptors by itself; the driver is told of
 * each buffer done and hands buffers back with an event.
 */

#define DT_DRV_COMPAT infineon_fx20_sip

#include <errno.h>
#include <soc.h>
#include <zephyr/device.h>
#include <zephyr/drivers/misc/infineon_fx20_sip/infineon_fx20_sip.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <cy_hbdma.h>
#include <cy_syslib.h>

LOG_MODULE_REGISTER(infineon_fx20_sip, CONFIG_INFINEON_FX20_SIP_LOG_LEVEL);

#define CHANNELS   CONFIG_INFINEON_FX20_SIP_CHANNELS
#define DEPTH      CONFIG_INFINEON_FX20_SIP_DEPTH
#define FIRST_DSCR DT_INST_PROP(0, first_descriptor)
/* For a wrap-up to finish; about 1 us was too short, 5 us enough */
#define WRAPUP_US  20

/*
 * The DMA finds descriptor n at the start of the buffer RAM + 16n. The USB
 * driver has the first 128 and its buffers from the 256th.
 */
BUILD_ASSERT(FIRST_DSCR >= 128 && FIRST_DSCR + CHANNELS * DEPTH <= 256,
	     "the sockets' descriptors must be within 128 to 255");

#define DSCR_FLAG(name) LVDSSS_LVDS_ADAPTER_DMA_SCK_DSCR_##name##_Msk
#define SCK_FLAG(name)  LVDSSS_LVDS_ADAPTER_DMA_SCK_##name##_Msk

struct sip_channel {
	fx20_sip_rx_cb_t rx_cb;
	fx20_sip_tx_cb_t tx_cb;
	void *user_data;
	/* Receiving: the buffers, size bytes each */
	uint8_t *mem;
	uint32_t size;
	/* Sending: the buffers queued */
	const uint8_t *sent[DEPTH];
	uint8_t socket;
	uint8_t count;
	/* The oldest buffer with the application (rx) or the DMA (tx), and how many */
	uint8_t head;
	uint8_t held;
	bool used;
	bool tx;
};

struct sip_data {
	cy_stc_lvds_context_t lvds;
	cy_stc_hbdma_context_t hbdma;
	struct k_spinlock lock;
	struct sip_channel ch[CHANNELS];
	fx20_sip_event_cb_t event_cb;
	void *event_data;
	uint8_t loaded; /* the ports */
	uint8_t used;   /* the ports loaded since boot */
	uint32_t received; /* the sockets that have, since their port was loaded */
	bool en_64k;
};

struct sip_config {
	LVDSSS_LVDS_Type *base;
	void (*irq_config)(void);
};

static cy_hbdma_socket_id_t socket_id(const struct sip_channel *ch)
{
	return (cy_hbdma_socket_id_t)(CY_HBDMA_LVDS_SOCKET_00 + ch->socket);
}

static uint16_t dscr_index(const struct sip_data *data, const struct sip_channel *ch,
			   const uint32_t slot)
{
	return FIRST_DSCR + (ch - data->ch) * DEPTH + slot;
}

static uint32_t dscr_size(const struct sip_data *data, const struct sip_channel *ch,
			  const uint32_t slot)
{
	const uint32_t at = CY_HBDMA_GET_DESC_ADDR(dscr_index(data, ch, slot));

	return ((const volatile cy_stc_hbdma_desc_t *)at)->size;
}

static void dscr_write(const struct sip_data *data, const struct sip_channel *ch,
		       const uint32_t slot, const uint8_t *buf, const uint32_t size)
{
	const uint32_t id = (uint32_t)socket_id(ch);
	const uint32_t next = dscr_index(data, ch, (slot + 1U) % ch->count);
	cy_stc_hbdma_desc_t dscr = {
		.pBuffer = (uint8_t *)buf,
		.chain = next | (next << 16),
		.size = size,
	};

	/* The socket's side of the descriptor, and 0x3f for the CPU's */
	if (ch->tx) {
		dscr.sync = (id & 0x0fU) | ((id & 0xf0U) << 4) | (0x3fUL << 24) |
			    DSCR_FLAG(SYNC_EN_CONS_EVENT) | DSCR_FLAG(SYNC_EN_CONS_INT);
	} else {
		dscr.sync = (0x3fUL << 8) | ((id & 0x0fU) << 16) | ((id & 0xf0U) << 20) |
			    DSCR_FLAG(SYNC_EN_PROD_EVENT) | DSCR_FLAG(SYNC_EN_PROD_INT);
	}
	(void)Cy_HBDma_SetDescriptor(dscr_index(data, ch, slot), &dscr);
}

static struct sip_channel *channel_of(struct sip_data *data, const uint8_t socket)
{
	ARRAY_FOR_EACH_PTR(data->ch, ch) {
		if (ch->used && ch->socket == socket) {
			return ch;
		}
	}
	return NULL;
}

/*
 * Clear what a port's DMA adapter kept from earlier streams, before any of its
 * threads is set up: see CONFIG_INFINEON_FX20_SIP_ADAPTER_RESET. It stops all of
 * the adapter's sockets and takes 100 us, with the lock held by the caller.
 */
static void adapter_reset(struct sip_data *data, const uint8_t port)
{
	if (!IS_ENABLED(CONFIG_INFINEON_FX20_SIP_ADAPTER_RESET) ||
	    (data->loaded & BIT(port)) == 0U) {
		return;
	}
	ARRAY_FOR_EACH_PTR(data->ch, ch) {
		if (ch->used && ch->socket / 16U == port) {
			return;
		}
	}
	Cy_HBDma_Reset(&data->hbdma, false, port == 0U, port == 1U);
}

/* Find and claim a channel for a socket; the caller holds the lock */
static struct sip_channel *channel_claim(struct sip_data *data, const uint8_t socket, int *err)
{
	struct sip_channel *free = NULL;

	ARRAY_FOR_EACH_PTR(data->ch, ch) {
		if (ch->used && ch->socket == socket) {
			*err = -EBUSY;
			return NULL;
		}
		if (!ch->used && free == NULL) {
			free = ch;
		}
	}
	if (free == NULL) {
		*err = -ENOMEM;
		return NULL;
	}
	*free = (struct sip_channel){.used = true, .socket = socket};

	return free;
}

static void channel_run(struct sip_data *data, const struct sip_channel *ch)
{
	cy_stc_hbdma_sockconfig_t conf = {
		.actDscrIndex = dscr_index(data, ch, 0U),
		.reqXferSize = 0U, /* no end */
		.intrMask =
			SCK_FLAG(INTR_MASK_ERROR) | (ch->tx ? SCK_FLAG(INTR_MASK_CONSUME_EVENT)
							    : SCK_FLAG(INTR_MASK_PRODUCE_EVENT)),
		.status = SCK_FLAG(STATUS_TRUNCATE) | SCK_FLAG(STATUS_SUSP_TRANS) |
			  (ch->tx ? SCK_FLAG(STATUS_EN_CONS_EVENTS)
				  : SCK_FLAG(STATUS_EN_PROD_EVENTS)),
	};

	(void)Cy_HBDma_SetSocketConfig(&data->hbdma, socket_id(ch), &conf);
	(void)Cy_HBDma_SocketEnable(&data->hbdma, socket_id(ch));
}

/* Whether a socket has a buffer open */
static bool sck_active(struct sip_data *data, const struct sip_channel *ch)
{
	cy_stc_hbdma_sock_t stat;

	(void)Cy_HBDma_GetSocketStatus(&data->hbdma, socket_id(ch), &stat);

	return CY_HBDMA_STATUS_TO_SOCK_STATE(stat.status) == CY_HBDMA_SOCK_STATE_ACTIVE;
}

/*
 * A receiving socket disabled while it is filling a buffer leaves something in
 * the FX20 that the adapter reset does not clear: about half of the next runs
 * then lose data. Closing the buffer first, with a wrap-up, avoids that. A
 * second request, for the buffer opened next, helps when data is still arriving.
 *
 * Only an active socket is asked: otherwise the request stays pending, cannot
 * be withdrawn, and can suspend the socket in later runs.
 */
static void rx_flush(struct sip_data *data, const struct sip_channel *ch)
{
	for (int i = 0; i < 2 && sck_active(data, ch); i++) {
		(void)Cy_HBDma_SocketSetWrapUp(&data->hbdma, socket_id(ch));
		k_busy_wait(WRAPUP_US);
	}
}

static void report(const struct device *dev, const enum fx20_sip_event event, const uint8_t index,
		   const uint32_t code)
{
	const struct sip_data *data = dev->data;

	if (data->event_cb != NULL) {
		data->event_cb(dev, event, index, code, data->event_data);
	}
}

/* Hand over the buffers the socket has filled */
static void rx_reap(const struct device *dev, struct sip_channel *ch)
{
	struct sip_data *data = dev->data;

	while (true) {
		k_spinlock_key_t key = k_spin_lock(&data->lock);
		uint32_t slot, size;

		if (!ch->used || ch->held == ch->count) {
			k_spin_unlock(&data->lock, key);
			break;
		}
		slot = (ch->head + ch->held) % ch->count;
		/* The DMA's writes pass the read cache by: descriptor and data */
		fx20_evict_read_cache();
		size = dscr_size(data, ch, slot);
		if ((size & DSCR_FLAG(SIZE_BUFFER_OCCUPIED)) == 0U) {
			k_spin_unlock(&data->lock, key);
			break;
		}
		ch->held++;
		k_spin_unlock(&data->lock, key);

		ch->rx_cb(dev, ch->socket, ch->mem + slot * ch->size,
			  CY_HBDMA_DSCR_GET_BYTECNT(data->en_64k, size),
			  (size & DSCR_FLAG(SIZE_EOP)) != 0U, ch->user_data);
	}
}

/* Report the buffers the socket has emptied */
static void tx_reap(const struct device *dev, struct sip_channel *ch)
{
	struct sip_data *data = dev->data;

	while (true) {
		k_spinlock_key_t key = k_spin_lock(&data->lock);
		const uint8_t *buf;

		if (!ch->used || ch->held == 0U) {
			k_spin_unlock(&data->lock, key);
			break;
		}
		fx20_evict_read_cache();
		if ((dscr_size(data, ch, ch->head) & DSCR_FLAG(SIZE_BUFFER_OCCUPIED)) != 0U) {
			k_spin_unlock(&data->lock, key);
			break;
		}
		buf = ch->sent[ch->head];
		ch->head = (ch->head + 1U) % ch->count;
		ch->held--;
		k_spin_unlock(&data->lock, key);

		if (ch->tx_cb != NULL) {
			ch->tx_cb(dev, ch->socket, buf, ch->user_data);
		}
	}
}

/* Called from the DMA adapters' interrupt handlers */
static bool dma_event(cy_hbdma_socket_id_t sock, cy_en_hbdma_sock_evt_t type, uint32_t dscr,
		      void *ctx)
{
	const struct device *dev = ctx;
	struct sip_data *data = dev->data;
	const uint8_t socket = (uint8_t)(sock - CY_HBDMA_LVDS_SOCKET_00);
	struct sip_channel *ch = channel_of(data, socket);

	ARG_UNUSED(dscr);

	if (type == CY_HBDMA_SOCK_ERROR_EVT) {
		report(dev, FX20_SIP_EVT_DMA_ERROR, socket, 0U);
	} else if (ch != NULL && type == CY_HBDMA_SOCK_PRODUCE_EVT && !ch->tx) {
		rx_reap(dev, ch);
	} else if (ch != NULL && type == CY_HBDMA_SOCK_CONSUME_EVT && ch->tx) {
		tx_reap(dev, ch);
	}

	return false;
}

static void gpif_event(uint8_t port, cy_en_lvds_gpif_event_type_t event, void *ctx)
{
	report(ctx, FX20_SIP_EVT_GPIF, port, event);
}

static void gpif_error(uint8_t port, cy_en_lvds_gpif_error_t error, void *ctx)
{
	report(ctx, FX20_SIP_EVT_GPIF_ERROR, port, error);
}

static void thread_error(cy_en_lvds_gpif_thread_no_t thread, cy_en_lvds_gpif_thread_error_t error,
			 void *ctx)
{
	report(ctx, FX20_SIP_EVT_THREAD_ERROR, thread, error);
}

static void thread_event(cy_en_lvds_gpif_thread_no_t thread, cy_en_lvds_gpif_thread_event_t event,
			 void *ctx)
{
	ARG_UNUSED(thread);
	ARG_UNUSED(event);
	ARG_UNUSED(ctx);
}

static void phy_event(uint8_t port, cy_en_lvds_phy_events_t event, void *ctx)
{
	report(ctx, FX20_SIP_EVT_PHY, port, event);
}

static void low_power_event(cy_en_lvds_low_power_events_t event, void *ctx)
{
	ARG_UNUSED(event);
	ARG_UNUSED(ctx);
}

static cy_stc_lvds_app_cb_t callbacks = {
	.gpif_events = gpif_event,
	.gpif_error = gpif_error,
	.gpif_thread_error = thread_error,
	.gpif_thread_event = thread_event,
	.phy_events = phy_event,
	.low_power_events = low_power_event,
};

int fx20_sip_load(const struct device *dev, uint8_t port, const cy_stc_lvds_config_t *config)
{
	const struct sip_config *cfg = dev->config;
	struct sip_data *data = dev->data;
	cy_en_lvds_status_t status;

	if (port >= FX20_SIP_PORTS || config == NULL) {
		return -EINVAL;
	}
	if (IS_ENABLED(CONFIG_INFINEON_FX20_SIP_ADAPTER_RESET)) {
		/* Resetting one port's adapter leaves the other's unusable */
		if ((data->used & ~BIT(port)) != 0U) {
			LOG_ERR("port %u: only one port, see "
				"CONFIG_INFINEON_FX20_SIP_ADAPTER_RESET", port);
			return -ENOTSUP;
		}
		/* A socket still in use would keep the adapter from its reset */
		ARRAY_FOR_EACH_PTR(data->ch, ch) {
			if (ch->used && ch->socket / 16U == port) {
				return -EBUSY;
			}
		}
	}
	status = Cy_LVDS_Init(cfg->base, port, config, &data->lvds);
	if (status == CY_LVDS_LINK_ALREADY_ENABLED) {
		return -EBUSY;
	}
	if (status != CY_LVDS_SUCCESS) {
		LOG_ERR("port %u: configuration rejected (0x%x)", port, status);
		return -EIO;
	}
	data->loaded |= BIT(port);
	data->used |= BIT(port);
	data->received &= ~(BIT_MASK(16) << (16U * port));

	return 0;
}

int fx20_sip_unload(const struct device *dev, uint8_t port)
{
	const struct sip_config *cfg = dev->config;
	struct sip_data *data = dev->data;

	if (port >= FX20_SIP_PORTS || (data->loaded & BIT(port)) == 0U) {
		return -EINVAL;
	}
	ARRAY_FOR_EACH_PTR(data->ch, ch) {
		if (!ch->used) {
			continue;
		}
		if (!ch->tx) {
			if (ch->socket / 16U == port) {
				rx_flush(data, ch);
			}
		} else if (ch->held != 0U) {
			LOG_WRN("socket %u still sending: its adapter may stall until reset",
				ch->socket);
		}
	}
	if (Cy_LVDS_Deinit(cfg->base, port, &data->lvds) != CY_LVDS_SUCCESS) {
		return -EIO;
	}
	data->loaded &= ~BIT(port);
	if (data->loaded == 0U) {
		Cy_LVDS_Disable(cfg->base);
	}

	return 0;
}

int fx20_sip_enable(const struct device *dev)
{
	const struct sip_config *cfg = dev->config;
	struct sip_data *data = dev->data;
	k_spinlock_key_t key;

	if (data->loaded == 0U) {
		return -EINVAL;
	}
	Cy_LVDS_SetInterruptMask(cfg->base,
				 LVDSSS_LVDS_LVDS_INTR_WD0_LNK0_TRAINING_DONE_Msk |
					 LVDSSS_LVDS_LVDS_INTR_WD0_LNK1_TRAINING_DONE_Msk |
					 LVDSSS_LVDS_LVDS_INTR_WD0_LNK0_TRAINING_BLK_DETECTED_Msk |
					 LVDSSS_LVDS_LVDS_INTR_WD0_LNK1_TRAINING_BLK_DETECTED_Msk |
					 LVDSSS_LVDS_LVDS_INTR_WD0_PHY_LINK0_INTERRUPT_Msk |
					 LVDSSS_LVDS_LVDS_INTR_WD0_PHY_LINK1_INTERRUPT_Msk |
					 LVDSSS_LVDS_LVDS_INTR_WD0_THREAD0_ERR_Msk |
					 LVDSSS_LVDS_LVDS_INTR_WD0_THREAD1_ERR_Msk |
					 LVDSSS_LVDS_LVDS_INTR_WD0_THREAD2_ERR_Msk |
					 LVDSSS_LVDS_LVDS_INTR_WD0_THREAD3_ERR_Msk |
					 LVDSSS_LVDS_LVDS_INTR_MASK_WD0_GPIF0_INTERRUPT_Msk |
					 LVDSSS_LVDS_LVDS_INTR_MASK_WD0_GPIF1_INTERRUPT_Msk);
	Cy_LVDS_Enable(cfg->base);
	/* Now, before any thread is set up: sending needs that order */
	key = k_spin_lock(&data->lock);
	for (uint8_t port = 0U; port < FX20_SIP_PORTS; port++) {
		adapter_reset(data, port);
	}
	k_spin_unlock(&data->lock, key);

	return 0;
}

int fx20_sip_thread_config(const struct device *dev, uint8_t thread, uint8_t socket,
			   bool flag_on_data, uint16_t watermark, uint8_t burst)
{
	const struct sip_config *cfg = dev->config;

	/* Threads 0 and 1 belong to port 0 and its sockets 0-15, 2 and 3 to port 1 */
	if (thread >= FX20_SIP_THREADS || socket >= FX20_SIP_SOCKETS ||
	    socket / 16U != thread / 2U) {
		return -EINVAL;
	}
	if (Cy_LVDS_GpifThreadConfig(cfg->base, thread, socket % 16U, flag_on_data, watermark,
				     burst) != CY_LVDS_SUCCESS) {
		return -EINVAL;
	}

	return 0;
}

int fx20_sip_start(const struct device *dev, uint8_t port, uint8_t state, uint8_t alpha)
{
	const struct sip_config *cfg = dev->config;
	const struct sip_data *data = dev->data;

	if (port >= FX20_SIP_PORTS || (data->loaded & BIT(port)) == 0U) {
		return -EINVAL;
	}
	if (Cy_LVDS_GpifSMStart(cfg->base, port, state, alpha) != CY_LVDS_SUCCESS) {
		return -EIO;
	}

	return 0;
}

int fx20_sip_stop(const struct device *dev, uint8_t port)
{
	const struct sip_config *cfg = dev->config;
	const struct sip_data *data = dev->data;

	if (port >= FX20_SIP_PORTS || (data->loaded & BIT(port)) == 0U) {
		return -EINVAL;
	}
	if (Cy_LVDS_GpifSMStop(cfg->base, port) != CY_LVDS_SUCCESS) {
		return -EIO;
	}

	return 0;
}

int fx20_sip_set_cpu_lambda(const struct device *dev, uint8_t port, bool value)
{
	const struct sip_config *cfg = dev->config;
	struct sip_data *data = dev->data;
	k_spinlock_key_t key;

	if (port >= FX20_SIP_PORTS || (data->loaded & BIT(port)) == 0U) {
		return -EINVAL;
	}
	/* The library reads and writes back the register */
	key = k_spin_lock(&data->lock);
	if (value) {
		Cy_LVDS_GpifSetFwTrig(cfg->base, port);
	} else {
		Cy_LVDS_GpifClearFwTrig(cfg->base, port);
	}
	k_spin_unlock(&data->lock, key);

	return 0;
}

void fx20_sip_set_event_callback(const struct device *dev, fx20_sip_event_cb_t cb, void *user_data)
{
	struct sip_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);

	data->event_cb = cb;
	data->event_data = user_data;
	k_spin_unlock(&data->lock, key);
}

static bool buffer_ok(const void *buf, const uint32_t len)
{
	return fx20_in_buffer_ram(buf) && IS_ALIGNED(buf, 16) && len > 0U &&
	       len <= FX20_SIP_MAX_SIZE;
}

int fx20_sip_rx_start(const struct device *dev, uint8_t socket, uint8_t *mem, uint32_t size,
		      uint32_t count, fx20_sip_rx_cb_t cb, void *user_data)
{
	struct sip_data *data = dev->data;
	struct sip_channel *ch;
	k_spinlock_key_t key;
	int err = 0;

	if (socket >= FX20_SIP_SOCKETS || cb == NULL || count < 1U || count > DEPTH ||
	    !buffer_ok(mem, size) || (size % 32U) != 0U) {
		return -EINVAL;
	}

	key = k_spin_lock(&data->lock);
	/* Only a reset makes a socket fit to receive again, and that is at enable */
	if (IS_ENABLED(CONFIG_INFINEON_FX20_SIP_ADAPTER_RESET) &&
	    (data->received & BIT(socket)) != 0U) {
		k_spin_unlock(&data->lock, key);
		return -EALREADY;
	}
	ch = channel_claim(data, socket, &err);
	if (ch != NULL) {
		data->received |= BIT(socket);
		ch->rx_cb = cb;
		ch->user_data = user_data;
		ch->mem = mem;
		ch->size = size;
		ch->count = count;
		(void)Cy_HBDma_SocketDisable(&data->hbdma, socket_id(ch));
		for (uint32_t slot = 0U; slot < count; slot++) {
			dscr_write(data, ch, slot, mem + slot * size,
				   CY_HBDMA_DSCR_SET_SIZE_BY_COUNT(data->en_64k, 0U, size));
		}
		channel_run(data, ch);
	}
	k_spin_unlock(&data->lock, key);

	return err;
}

int fx20_sip_rx_release(const struct device *dev, uint8_t socket)
{
	struct sip_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	struct sip_channel *ch = channel_of(data, socket);

	if (ch == NULL || ch->tx || ch->held == 0U) {
		k_spin_unlock(&data->lock, key);
		return -ENOENT;
	}
	dscr_write(data, ch, ch->head, ch->mem + ch->head * ch->size,
		   CY_HBDMA_DSCR_SET_SIZE_BY_COUNT(data->en_64k, 0U, ch->size));
	ch->head = (ch->head + 1U) % ch->count;
	ch->held--;
	(void)Cy_HBDma_SendSocketEvent(&data->hbdma, socket_id(ch), false);
	k_spin_unlock(&data->lock, key);

	return 0;
}

int fx20_sip_tx_start(const struct device *dev, uint8_t socket, fx20_sip_tx_cb_t cb,
		      void *user_data)
{
	struct sip_data *data = dev->data;
	struct sip_channel *ch;
	k_spinlock_key_t key;
	int err = 0;

	if (socket >= FX20_SIP_SOCKETS) {
		return -EINVAL;
	}

	key = k_spin_lock(&data->lock);
	ch = channel_claim(data, socket, &err);
	if (ch != NULL) {
		ch->tx = true;
		ch->tx_cb = cb;
		ch->user_data = user_data;
		ch->count = DEPTH;
		(void)Cy_HBDma_SocketDisable(&data->hbdma, socket_id(ch));
		for (uint32_t slot = 0U; slot < DEPTH; slot++) {
			dscr_write(data, ch, slot, NULL, 0U);
		}
		channel_run(data, ch);
	}
	k_spin_unlock(&data->lock, key);

	return err;
}

int fx20_sip_tx(const struct device *dev, uint8_t socket, const uint8_t *buf, uint32_t len)
{
	struct sip_data *data = dev->data;
	struct sip_channel *ch;
	k_spinlock_key_t key;
	uint32_t slot, size;

	if (!buffer_ok(buf, len)) {
		return -EINVAL;
	}

	key = k_spin_lock(&data->lock);
	ch = channel_of(data, socket);
	if (ch == NULL || !ch->tx) {
		k_spin_unlock(&data->lock, key);
		return -ENOENT;
	}
	if (ch->held == ch->count) {
		k_spin_unlock(&data->lock, key);
		return -EAGAIN;
	}
	slot = (ch->head + ch->held) % ch->count;
	size = CY_HBDMA_DSCR_SET_SIZE_BY_COUNT(data->en_64k, 0U, len);
	size = CY_HBDMA_DSCR_SET_BYTECNT(data->en_64k, size, len);
	ch->sent[slot] = buf;
	dscr_write(data, ch, slot, buf, size | DSCR_FLAG(SIZE_BUFFER_OCCUPIED));
	ch->held++;
	__DMB();
	(void)Cy_HBDma_SendSocketEvent(&data->hbdma, socket_id(ch), true);
	k_spin_unlock(&data->lock, key);

	return 0;
}

int fx20_sip_socket_stop(const struct device *dev, uint8_t socket)
{
	struct sip_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	struct sip_channel *ch = channel_of(data, socket);

	if (ch == NULL) {
		k_spin_unlock(&data->lock, key);
		return -ENOENT;
	}
	/* Cut off while sending, the DMA adapter sends nothing more until reset */
	if (ch->tx && ch->held != 0U && data->loaded != 0U) {
		k_spin_unlock(&data->lock, key);
		return -EBUSY;
	}
	if (!ch->tx && (data->loaded & BIT(socket / 16U)) != 0U) {
		rx_flush(data, ch);
	}
	(void)Cy_HBDma_SocketDisable(&data->hbdma, socket_id(ch));
	ch->used = false;
	k_spin_unlock(&data->lock, key);

	return 0;
}

static void lvds_isr(const struct device *dev)
{
	const struct sip_config *cfg = dev->config;
	struct sip_data *data = dev->data;

	Cy_LVDS_IrqHandler(cfg->base, &data->lvds);
}

static void adapter0_isr(const struct device *dev)
{
	struct sip_data *data = dev->data;

	(void)Cy_HBDma_HandleInterrupts(&data->hbdma, CY_HBDMA_ADAP_LVDS_0);
}

static void adapter1_isr(const struct device *dev)
{
	struct sip_data *data = dev->data;

	(void)Cy_HBDma_HandleInterrupts(&data->hbdma, CY_HBDMA_ADAP_LVDS_1);
}

static int sip_init(const struct device *dev)
{
	const struct sip_config *cfg = dev->config;
	struct sip_data *data = dev->data;

	data->en_64k = Cy_SysLib_GetDeviceRevision() != 0x11U;
	/* Only the interface's adapters: the USB driver sets up its own */
	if (Cy_HBDma_Init(cfg->base, NULL, &data->hbdma, 0U, 0U) != CY_HBDMA_SUCCESS) {
		return -EIO;
	}
	Cy_HBDma_SetInterruptCallback(&data->hbdma, dma_event, (void *)dev);
	Cy_LVDS_RegisterCallback(cfg->base, &callbacks, &data->lvds, (void *)dev);
	cfg->irq_config();

	return 0;
}

#define SIP_IRQ(idx, isr)                                                                          \
	IRQ_CONNECT(DT_INST_IRQ_BY_IDX(0, idx, irq), DT_INST_IRQ_BY_IDX(0, idx, priority), isr,    \
		    DEVICE_DT_INST_GET(0), 0);                                                     \
	irq_enable(DT_INST_IRQ_BY_IDX(0, idx, irq))

static void irq_config(void)
{
	SIP_IRQ(0, lvds_isr);
	SIP_IRQ(1, adapter0_isr);
	SIP_IRQ(2, adapter1_isr);
}

static struct sip_data sip_data;

static const struct sip_config sip_config = {
	.base = (LVDSSS_LVDS_Type *)DT_INST_REG_ADDR(0),
	.irq_config = irq_config,
};

DEVICE_DT_INST_DEFINE(0, sip_init, NULL, &sip_data, &sip_config, POST_KERNEL,
		      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, NULL);
