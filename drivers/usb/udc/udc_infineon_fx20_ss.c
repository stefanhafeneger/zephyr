/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * SuperSpeed (5 Gbps) half of the EZ-USB FX20 device controller driver.
 *
 * USBFXStack's controller abstraction layer (cy_usbss_cal_drv) drives the
 * controller and reports link events and SETUP packets as messages. The
 * high-bandwidth DMA moves data between the controller's sockets, one per
 * endpoint direction, and the chip's buffer RAM, where USBFXStack keeps all
 * DMA memory. A stack buffer that lies there is used as it is, for more than
 * one packet; the CPU copies others through the driver's own buffers there,
 * which limits the speed to a small part of the link's. The order of the steps
 * follows USBFXStack's own device stack (cy_usb_usbd), which is not used here.
 *
 * The link's PLL only locks once the Hi-Speed PHY is powered, so the Hi-Speed
 * half has to be initialised first.
 */

#define DT_DRV_COMPAT infineon_fx20_udc

#include "udc_infineon_fx20.h"

#include <string.h>

#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <cy_sysclk.h>
#include <cy_syslib.h>
#include <cy_tcpwm_counter.h>

LOG_MODULE_DECLARE(udc_infineon_fx20, CONFIG_UDC_DRIVER_LOG_LEVEL);

#define EP0_MPS_SS 512U
#define BUF_SIZE   CONFIG_UDC_INFINEON_FX20_SS_BUFFER_SIZE

/* Failures in a row before staying at USB 2.0, as the FX3 driver and USBFXStack allow */
#define SS_TRIES     5U
/* From the USB 2.0 reset to the next try, as USBFXStack waits: enumeration is over */
#define SS_TRY_DELAY K_MSEC(400)

BUILD_ASSERT(BUF_SIZE % 1024 == 0, "A buffer holds whole packets");

/* 16-bit peripheral clock divider number for the 1 MHz of the PHYs' ADC */
#define SAR_DIV 1U

/*
 * As USBFXStack waits after disabling a running socket. One that finished its
 * transfer is at rest already, and waiting there would cost every transfer.
 */
#define SOCKET_IDLE_US 50U
/* A microframe, as long as the controller layer waits after NRDY */
#define NRDY_WAIT_US 125U
/* U1 and U2 stay rejected this long after a transfer, as in Infineon's examples */
#define LPM_HOLD_MS  100U
/* Lets a request the controller accepted just before take the link down */
#define LPM_ENTRY_US 10U
/* A device may take up to 2047 us to leave U2 */
#define LPM_EXIT_US  5000U
/* Out of U3 to U0 took 2.2 ms with a Raspberry Pi 5 as the host */
#define LINK_U0_TIMEOUT_US 20000U
/* The Device Notification's type (USB 3.2), the library's CY_USBD_NOTIF_FUNC_WAKE */
#define NOTIF_FUNCTION_WAKE 1U

/* What one descriptor moves in the stack's buffer: whole packets, below 64 KB */
#define DIRECT_MAX   0xFC00U
#define DIRECT_ALIGN 16U

/* The IN endpoints' retry buffer: 16 KB in blocks of one packet's 256 words */
#define RETRY_BLOCKS 64U

#define HBW_NODE   DT_INST_PHANDLE(0, memory_region)
#define DSCR_COUNT 128U

/*
 * The layout of the buffer RAM; the DMA finds descriptor n at its base + 16n.
 * The sensor interface driver keeps its descriptors in the reserved part.
 */
struct ss_memory {
	cy_stc_hbdma_desc_t dscr[DSCR_COUNT];
	uint8_t reserved[4096U - DSCR_COUNT * sizeof(cy_stc_hbdma_desc_t)];
	uint8_t buf[2][NUM_SCKS][BUF_SIZE];
};

BUILD_ASSERT(HBW_BASE == CY_HBW_SRAM_BASE_ADDR);
BUILD_ASSERT(sizeof(struct ss_memory) <= DT_REG_SIZE(HBW_NODE));
BUILD_ASSERT(1U + 2U * NUM_SCKS + NUM_EPS * FX20_RING <= DSCR_COUNT);
BUILD_ASSERT(NUM_SCKS <= 16U, "Streams take DMA sockets past the endpoints'");

#define SS_MEM ((struct ss_memory *)DT_REG_ADDR(HBW_NODE))

/* The controller layer takes its time from this */
uint32_t Cy_USBD_GetTimerTick(void)
{
	return k_uptime_get_32();
}

static cy_en_usb_endp_dir_t cal_dir(const uint8_t addr)
{
	return USB_EP_DIR_IS_IN(addr) ? CY_USB_ENDP_DIR_IN : CY_USB_ENDP_DIR_OUT;
}

static cy_hbdma_socket_id_t socket_of(const uint8_t addr)
{
	const uint32_t first =
		USB_EP_DIR_IS_IN(addr) ? CY_HBDMA_USBEG_SOCKET_00 : CY_HBDMA_USBIN_SOCKET_00;

	return (cy_hbdma_socket_id_t)(first + USB_EP_GET_IDX(addr));
}

/* Descriptor 0 stays unused */
static uint16_t dscr_of(const uint8_t addr)
{
	return 1U + (USB_EP_DIR_IS_IN(addr) ? NUM_SCKS : 0U) + USB_EP_GET_IDX(addr);
}

static uint8_t *buffer_of(const uint8_t addr)
{
	return SS_MEM->buf[USB_EP_DIR_IS_IN(addr) ? DIR_IN : DIR_OUT][USB_EP_GET_IDX(addr)];
}

static bool dma_reaches(const void *const ptr)
{
	return fx20_in_buffer_ram(ptr) && IS_ALIGNED(ptr, DIRECT_ALIGN);
}

/* By words: the memcpy of a size optimized build moves bytes, far too slow here */
static void copy(void *const dst, const void *const src, size_t len)
{
	uint8_t *to = dst;
	const uint8_t *from = src;

	for (; len >= 4U; len -= 4U, to += 4, from += 4) {
		UNALIGNED_PUT(UNALIGNED_GET((const uint32_t *)from), (uint32_t *)to);
	}
	for (; len > 0U; len--) {
		*to++ = *from++;
	}
}

/*
 * Bulk streams: stream 1 goes over the endpoint's own DMA socket, streams 2 and
 * up over sockets past the endpoints'. A socket is named like an endpoint
 * address, and an endpoint without streams is just its own. The buffers of all
 * streams wait in the endpoint's queue: the stack only has it cancelled if it
 * holds something.
 */
static uint8_t stream_sck(const uint8_t addr, const uint32_t stream)
{
	return stream <= 1U ? addr : (addr & USB_EP_DIR_MASK) | (NUM_EPS + stream - 2U);
}

static struct udc_ep_config *sck_cfg(const struct device *dev, const uint8_t sck)
{
	const struct fx20_ep *state = fx20_ep_state(dev, sck);

	return udc_get_ep_cfg(dev, state->stream != 0U ? state->owner : sck);
}

/* The sockets of an endpoint, as a mask of their numbers */
static uint32_t sockets_of(const struct device *dev, const uint8_t addr)
{
	uint32_t mask = BIT(USB_EP_GET_IDX(addr));

	for (uint32_t i = NUM_EPS; i < NUM_SCKS; i++) {
		const struct fx20_ep *state =
			fx20_ep_state(dev, (addr & USB_EP_DIR_MASK) | i);

		if (state->stream != 0U && state->owner == addr) {
			mask |= BIT(i);
		}
	}

	return mask;
}

/* The oldest buffer that is for this socket */
static struct net_buf *sck_buf(const struct device *dev, const uint8_t sck)
{
	const struct fx20_ep *state = fx20_ep_state(dev, sck);
	struct net_buf *buf = udc_buf_peek(sck_cfg(dev, sck));

	while (buf != NULL && state->stream != 0U &&
	       udc_get_buf_info(buf)->stream_id != state->stream) {
		buf = (struct net_buf *)sys_sflist_peek_next((sys_sfnode_t *)&buf->node);
	}

	return buf;
}

static bool sck_busy(const struct device *dev, const uint8_t sck)
{
	const struct fx20_ep *state = fx20_ep_state(dev, sck);

	return state->stream != 0U ? state->busy : udc_ep_is_busy(udc_get_ep_cfg(dev, sck));
}

static void sck_set_busy(const struct device *dev, const uint8_t sck, const bool busy)
{
	struct fx20_ep *state = fx20_ep_state(dev, sck);

	if (state->stream != 0U) {
		state->busy = busy;
	} else {
		udc_ep_set_busy(udc_get_ep_cfg(dev, sck), busy);
	}
}

static bool any_busy(const struct device *dev, const uint8_t addr)
{
	const uint32_t scks = sockets_of(dev, addr);

	for (uint32_t i = 0U; i < NUM_SCKS; i++) {
		if ((scks & BIT(i)) != 0U &&
		    sck_busy(dev, (addr & USB_EP_DIR_MASK) | i)) {
			return true;
		}
	}

	return false;
}

/* The socket's oldest buffer is done with */
static void sck_complete(const struct device *dev, const uint8_t sck)
{
	struct udc_ep_config *cfg = sck_cfg(dev, sck);
	struct fx20_ep *state = fx20_ep_state(dev, sck);
	struct net_buf *buf;

	if (state->stream == 0U) {
		fx20_ep_complete(dev, cfg);
		return;
	}

	buf = sck_buf(dev, sck);
	state->busy = false;
	/* A stream's buffer can be in the middle of the queue */
	if (buf != NULL && k_queue_remove(&cfg->fifo._queue, buf)) {
		fx20_buf_done(dev, cfg, buf);
	}
}

static void link_hold(struct udc_fx20_data *data);

/*
 * Run one transfer: send len bytes of the buffer, or receive up to len into it,
 * short packets ending it.
 */
static void dma_start(const struct device *dev, const uint8_t addr, uint8_t *const buffer,
		      const uint32_t len)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	const cy_hbdma_socket_id_t sock = socket_of(addr);
	const uint32_t id = (uint32_t)sock;
	cy_stc_hbdma_sockconfig_t conf = {
		.actDscrIndex = dscr_of(addr),
		.reqXferSize = 1U,
		.intrMask = USB32DEV_ADAPTER_DMA_SCK_INTR_MASK_TRANS_DONE_Msk,
		.status = LVDSSS_LVDS_ADAPTER_DMA_SCK_STATUS_TRUNCATE_Msk |
			  LVDSSS_LVDS_ADAPTER_DMA_SCK_STATUS_SUSP_TRANS_Msk |
			  LVDSSS_LVDS_ADAPTER_DMA_SCK_STATUS_UNIT_Msk,
	};
	cy_stc_hbdma_desc_t dscr = {
		.pBuffer = buffer,
		.size = CY_HBDMA_DSCR_SET_SIZE_BY_COUNT(data->en_64k, 0U, len),
	};

	/* The descriptor names the socket, and asks for its events */
	if (USB_EP_DIR_IS_IN(addr)) {
		dscr.sync = (id & 0x0FU) | ((id & 0xF0U) << 4) |
			    LVDSSS_LVDS_ADAPTER_DMA_SCK_DSCR_SYNC_EN_CONS_EVENT_Msk |
			    LVDSSS_LVDS_ADAPTER_DMA_SCK_DSCR_SYNC_EN_CONS_INT_Msk | (0x3FUL << 24);
		dscr.chain = 0x0000FFFFUL;
		dscr.size = CY_HBDMA_DSCR_SET_BYTECNT(data->en_64k, dscr.size, len);
		dscr.size |= LVDSSS_LVDS_ADAPTER_DMA_SCK_DSCR_SIZE_BUFFER_OCCUPIED_Msk;
		conf.status |= LVDSSS_LVDS_ADAPTER_DMA_SCK_STATUS_EN_CONS_EVENTS_Msk;
	} else {
		dscr.sync = (0x3FUL << 8) | ((id & 0x0FU) << 16) | ((id & 0xF0U) << 20) |
			    LVDSSS_LVDS_ADAPTER_DMA_SCK_DSCR_SYNC_EN_PROD_EVENT_Msk |
			    LVDSSS_LVDS_ADAPTER_DMA_SCK_DSCR_SYNC_EN_PROD_INT_Msk;
		dscr.chain = 0xFFFF0000UL;
		conf.status |= LVDSSS_LVDS_ADAPTER_DMA_SCK_STATUS_EN_PROD_EVENTS_Msk;
	}

	link_hold(data);
	(void)Cy_HBDma_SocketDisable(&data->hbdma, sock);
	(void)Cy_HBDma_SetDescriptor(dscr_of(addr), &dscr);
	(void)Cy_HBDma_SetSocketConfig(&data->hbdma, sock, &conf);
	(void)Cy_HBDma_SocketEnable(&data->hbdma, sock);
}

/*
 * To the host, bulk buffers that the DMA can send as they are go into a ring of
 * descriptors which the socket follows by itself. Started one at a time, the
 * link would idle while software gets to the next one.
 */
static uint16_t ring_dscr(const uint8_t addr, const uint32_t slot)
{
	return 1U + 2U * NUM_SCKS + USB_EP_GET_IDX(addr) * FX20_RING + slot;
}

static bool ring_takes(const struct udc_ep_config *const cfg, const struct net_buf *const buf)
{
	return USB_EP_DIR_IS_IN(cfg->addr) && USB_EP_GET_IDX(cfg->addr) != 0U &&
	       (cfg->attributes & USB_EP_TRANSFER_TYPE_MASK) == USB_EP_TYPE_BULK &&
	       buf->len > 0U && buf->len <= DIRECT_MAX && dma_reaches(buf->data) &&
	       !udc_ep_buf_has_zlp(buf);
}

/* Write a slot's descriptor: full with buf's data, or empty without one */
static void ring_write(const struct device *dev, const uint8_t addr, const uint32_t slot,
		       const struct net_buf *const buf)
{
	const struct udc_fx20_data *data = udc_get_private(dev);
	const uint32_t id = (uint32_t)socket_of(addr);
	const uint32_t next = ring_dscr(addr, (slot + 1U) % FX20_RING);
	cy_stc_hbdma_desc_t dscr = {
		.sync = (id & 0x0FU) | ((id & 0xF0U) << 4) |
			LVDSSS_LVDS_ADAPTER_DMA_SCK_DSCR_SYNC_EN_CONS_EVENT_Msk |
			LVDSSS_LVDS_ADAPTER_DMA_SCK_DSCR_SYNC_EN_CONS_INT_Msk | (0x3FUL << 24),
		.chain = next | (next << 16),
	};

	if (buf != NULL) {
		dscr.pBuffer = buf->data;
		dscr.size = CY_HBDMA_DSCR_SET_SIZE_BY_COUNT(data->en_64k, 0U, buf->len);
		dscr.size = CY_HBDMA_DSCR_SET_BYTECNT(data->en_64k, dscr.size, buf->len);
		dscr.size |= LVDSSS_LVDS_ADAPTER_DMA_SCK_DSCR_SIZE_BUFFER_OCCUPIED_Msk;
	}
	(void)Cy_HBDma_SetDescriptor(ring_dscr(addr, slot), &dscr);
}

static void ring_start(const struct device *dev, const uint8_t addr)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	const struct fx20_ep *ep = fx20_ep_state(dev, addr);
	const cy_hbdma_socket_id_t sock = socket_of(addr);
	cy_stc_hbdma_sockconfig_t conf = {
		.actDscrIndex = ring_dscr(addr, ep->head),
		.reqXferSize = 0U, /* no end */
		.intrMask = USB32DEV_ADAPTER_DMA_SCK_INTR_MASK_CONSUME_EVENT_Msk,
		.status = LVDSSS_LVDS_ADAPTER_DMA_SCK_STATUS_TRUNCATE_Msk |
			  LVDSSS_LVDS_ADAPTER_DMA_SCK_STATUS_EN_CONS_EVENTS_Msk |
			  LVDSSS_LVDS_ADAPTER_DMA_SCK_STATUS_SUSP_TRANS_Msk,
	};

	link_hold(data);
	(void)Cy_HBDma_SocketDisable(&data->hbdma, sock);
	for (uint32_t i = 0U; i < FX20_RING; i++) {
		const uint32_t slot = (ep->head + i) % FX20_RING;

		ring_write(dev, addr, slot, i < ep->queued ? ep->ring[slot] : NULL);
	}
	(void)Cy_HBDma_SetSocketConfig(&data->hbdma, sock, &conf);
	(void)Cy_HBDma_SocketEnable(&data->hbdma, sock);
}

/*
 * The buffers in the ring stay queued until they are sent, as the stack expects:
 * it has nothing to cancel in an empty queue. Return the first of the queue that
 * is not in the ring. The queue is a list through the buffers' own nodes.
 */
static struct net_buf *ring_next(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct fx20_ep *ep = fx20_ep_state(dev, cfg->addr);
	struct net_buf *last;

	if (ep->queued == 0U) {
		return udc_buf_peek(cfg);
	}
	last = ep->ring[(ep->head + ep->queued - 1U) % FX20_RING];

	return (struct net_buf *)sys_sflist_peek_next((sys_sfnode_t *)&last->node);
}

/* Report the buffers the DMA has emptied, oldest first */
static void ring_reap(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct fx20_ep *ep = fx20_ep_state(dev, cfg->addr);

	/* The DMA clears a descriptor's full bit past the CPU's read cache */
	fx20_evict_read_cache();

	while (ep->queued != 0U) {
		const uint16_t at = ring_dscr(cfg->addr, ep->head);
		struct net_buf *buf;

		if ((*(volatile uint32_t *)&SS_MEM->dscr[at].size &
		     LVDSSS_LVDS_ADAPTER_DMA_SCK_DSCR_SIZE_BUFFER_OCCUPIED_Msk) != 0U) {
			break;
		}
		ep->head = (ep->head + 1U) % FX20_RING;
		ep->queued--;
		buf = udc_buf_get(cfg);
		net_buf_pull(buf, buf->len);
		udc_submit_ep_event(dev, buf, 0);
	}
}

/* After the socket has stopped: report what it sent and forget the rest */
static void ring_empty(const struct device *dev, struct udc_ep_config *const cfg)
{
	ring_reap(dev, cfg);
	fx20_ep_state(dev, cfg->addr)->queued = 0U;
}

/* Hand the ring what the queue holds, as far as it takes it */
static void ring_fill(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	struct fx20_ep *ep = fx20_ep_state(dev, cfg->addr);
	struct net_buf *buf;

	while (ep->queued < FX20_RING) {
		const uint32_t slot = (ep->head + ep->queued) % FX20_RING;

		buf = ring_next(dev, cfg);
		if (buf == NULL || !ring_takes(cfg, buf)) {
			break;
		}
		ep->ring[slot] = buf;
		ep->queued++;
		if (ep->running) {
			link_hold(data);
			ring_write(dev, cfg->addr, slot, buf);
			(void)Cy_HBDma_SendSocketEvent(&data->hbdma, socket_of(cfg->addr), true);
		}
	}

	if (ep->queued != 0U && !ep->running) {
		ring_start(dev, cfg->addr);
		ep->running = true;
	}
	if (ep->queued != 0U) {
		udc_ep_set_busy(cfg, true);
	}
}

/* Bytes a finished OUT transfer brought */
static uint32_t dma_count(const struct device *dev, const uint8_t addr)
{
	const struct udc_fx20_data *data = udc_get_private(dev);

	__DMB();

	return CY_HBDMA_DSCR_GET_BYTECNT(data->en_64k,
					 *(volatile uint32_t *)&SS_MEM->dscr[dscr_of(addr)].size);
}

/* Called from the DMA adapters' interrupt handlers */
static bool dma_event(cy_hbdma_socket_id_t sock, cy_en_hbdma_sock_evt_t type, uint32_t dscr,
		      void *ctx)
{
	const struct device *dev = ctx;
	const bool in = sock >= CY_HBDMA_USBEG_SOCKET_00 && sock <= CY_HBDMA_USBEG_SOCKET_15;
	const uint32_t idx = (uint32_t)sock & 0x0FU;
	const uint8_t addr = (in ? USB_EP_DIR_IN : 0U) | idx;
	struct fx20_msg msg = {.type = MSG_SS_DMA};

	ARG_UNUSED(dscr);

	if (idx < NUM_SCKS &&
	    (type == CY_HBDMA_SOCK_XFERDONE_EVT || type == CY_HBDMA_SOCK_CONSUME_EVT ||
	     type == CY_HBDMA_SOCK_ERROR_EVT)) {
		msg.data[0] = addr;
		msg.data[1] = fx20_ep_state(dev, addr)->seq | ((uint32_t)type << 8);
		fx20_post_msg(udc_get_private(dev), &msg);
	}

	return false;
}

/* Endpoint 0 */

void fx20_ss_ep0_ack(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	(void)Cy_USBSS_Cal_SendAckSetupDataStatusStage(&data->ss);
}

void fx20_ss_ep0_start(const struct device *dev, const uint8_t addr)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, addr);
	struct fx20_ep *ep = fx20_ep_state(dev, addr);
	struct net_buf *buf = udc_buf_peek(cfg);

	if (buf == NULL) {
		return;
	}

	if (USB_EP_DIR_IS_IN(addr)) {
		ep->len = MIN(buf->len, BUF_SIZE);
		copy(buffer_of(addr), buf->data, ep->len);
	} else {
		ep->len = MIN(MIN(net_buf_tailroom(buf), data->ctrl_len - buf->len), BUF_SIZE);
	}

	ep->direct = false;
	udc_ep_set_busy(cfg, true);
	dma_start(dev, addr, buffer_of(addr), ep->len);
}

/* Data endpoints */

/* Start the socket's next transfer, if it is not at one */
static void sck_next(const struct device *dev, const uint8_t sck)
{
	struct udc_ep_config *cfg = sck_cfg(dev, sck);
	struct fx20_ep *ep = fx20_ep_state(dev, sck);
	struct net_buf *buf;
	uint8_t *at;

	if (sck_busy(dev, sck)) {
		return;
	}

	buf = sck_buf(dev, sck);
	if (buf == NULL) {
		return;
	}

	if (USB_EP_DIR_IS_IN(sck)) {
		ep->direct = buf->len > 0U && dma_reaches(buf->data);
		/* A multiple of the packet size, unless it is the end */
		ep->len = MIN(buf->len, ep->direct ? DIRECT_MAX : BUF_SIZE);
		at = ep->direct ? buf->data : buffer_of(sck);
		if (!ep->direct) {
			copy(at, buf->data, ep->len);
		}
		if (ep->len == 0U) {
			udc_ep_buf_clear_zlp(buf);
		}
	} else {
		const uint32_t room = net_buf_tailroom(buf);

		/* Only with room for a whole packet: the DMA may fill what it is given */
		ep->direct = room >= cfg->mps && dma_reaches(net_buf_tail(buf));
		ep->len = MIN(room, ep->direct ? DIRECT_MAX : BUF_SIZE);
		if (is_iso(cfg)) { /* one service interval to a transfer */
			ep->len = MIN(ep->len,
				      cfg->mps * (cfg->ss_burst + 1U) * (cfg->ss_mult + 1U));
		}
		ep->len = MAX(ROUND_DOWN(ep->len, cfg->mps), cfg->mps);
		at = ep->direct ? net_buf_tail(buf) : buffer_of(sck);
	}

	sck_set_busy(dev, sck, true);
	ep->running = false; /* the ring's socket now does this one transfer */
	dma_start(dev, sck, at, ep->len);
}

void fx20_ss_ep_next(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct fx20_ep *ep = fx20_ep_state(dev, cfg->addr);

	if (cfg->stat.halted) {
		return;
	}

	if (ep->stream != 0U) {
		for (uint32_t stream = 1U; stream <= BIT(cfg->ss_streams); stream++) {
			sck_next(dev, stream_sck(cfg->addr, stream));
		}
		return;
	}

	/* The ring takes more while it runs, unless a single transfer does */
	if (ep->queued != 0U || !udc_ep_is_busy(cfg)) {
		ring_fill(dev, cfg);
	}
	sck_next(dev, cfg->addr);
}

/* Complete the buffers the DMA has emptied, and go on */
static void ring_done(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct fx20_ep *ep = fx20_ep_state(dev, cfg->addr);

	if (!ep->running) {
		return; /* a single transfer has the socket again */
	}

	ring_reap(dev, cfg);
	if (ep->queued == 0U) {
		udc_ep_set_busy(cfg, false);
	}
	fx20_ss_ep_next(dev, cfg);
}

/* A socket's transfer is done: addr is the socket's */
static void ep_done(const struct device *dev, const uint8_t addr)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	struct udc_ep_config *cfg = sck_cfg(dev, addr);
	struct fx20_ep *ep = fx20_ep_state(dev, addr);
	struct net_buf *buf = sck_buf(dev, addr);
	const bool control = USB_EP_GET_IDX(addr) == 0U;
	bool more = false;

	if (buf == NULL || !sck_busy(dev, addr)) {
		return;
	}

	if (USB_EP_DIR_IS_IN(addr)) {
		net_buf_pull(buf, ep->len);
		if (buf->len > 0U) {
			more = true;
		} else if (ep->len > 0U && udc_ep_buf_has_zlp(buf)) {
			udc_ep_buf_clear_zlp(buf);
			ep->len = 0U;
			ep->direct = false;
			dma_start(dev, addr, buffer_of(addr), 0U);
			return;
		}
	} else {
		const uint32_t size = dma_count(dev, addr);
		const uint32_t fits = MIN(size, net_buf_tailroom(buf));

		if (fits != size) {
			LOG_ERR("Buffer of ep 0x%02x too small for %u bytes", addr, size);
		}
		if (ep->direct) {
			net_buf_add(buf, fits);
		} else {
			copy(net_buf_add(buf, fits), buffer_of(addr), fits);
		}
		/* Full: go on, if the buffer and the transfer have room */
		if (size == ep->len) {
			more = control ? buf->len < data->ctrl_len && net_buf_tailroom(buf) > 0U
				       : !is_iso(cfg) && net_buf_tailroom(buf) > 0U;
		}
	}

	if (more) {
		sck_set_busy(dev, addr, false);
		if (control) {
			fx20_ss_ep0_start(dev, addr);
		} else {
			fx20_ss_ep_next(dev, cfg);
		}
		return;
	}

	sck_complete(dev, addr);
	if (!control) {
		fx20_ss_ep_next(dev, cfg);
	}
}

void fx20_ss_ep_stop(const struct device *dev, const uint8_t addr)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, addr);
	const uint32_t idx = USB_EP_GET_IDX(addr);
	const bool in = USB_EP_DIR_IS_IN(addr);
	const cy_en_usb_endp_dir_t dir = cal_dir(addr);
	const uint32_t scks = sockets_of(dev, addr);
	const bool busy = any_busy(dev, addr);
	/*
	 * Drop what the endpoint memory holds: anything to be sent, and part of
	 * a packet of a transfer that was receiving. Not by resetting the
	 * endpoint, which loses the sequence number, and during a transfer can
	 * leave it unable to send.
	 */
	const bool drop = idx != 0U && cfg->stat.enabled && (in || busy);
	unsigned int key;

	/* Let a burst that is on the wire end, and start no further one */
	if (drop) {
		(void)Cy_USBSS_Cal_EndpSetClearNrdy(&data->ss, idx, dir, true);
		k_busy_wait(NRDY_WAIT_US);
	}

	for (uint32_t i = 0U; i < NUM_SCKS; i++) {
		const uint8_t sck = (addr & USB_EP_DIR_MASK) | i;

		if ((scks & BIT(i)) == 0U) {
			continue;
		}
		key = irq_lock();
		(void)Cy_HBDma_SocketDisable(&data->hbdma, socket_of(sck));
		fx20_ep_state(dev, sck)->seq++;
		fx20_ep_state(dev, sck)->running = false;
		fx20_ep_state(dev, sck)->busy = false;
		irq_unlock(key);
	}

	/* Before a socket or a buffer is used again: let the DMA come to rest */
	if (busy) {
		k_busy_wait(SOCKET_IDLE_US);
	}

	if (drop) {
		for (uint32_t i = 0U; i < NUM_SCKS; i++) {
			volatile uint32_t *const epm = in ? &data->ss.pEpmBase->EEPM_ENDPOINT[i]
							  : &data->ss.pEpmBase->IEPM_ENDPOINT[i];
			uint32_t value;

			if ((scks & BIT(i)) == 0U) {
				continue;
			}
			value = *epm;
			*epm = value | (in ? USB32DEV_EPM_EEPM_ENDPOINT_SOCKET_FLUSH_Msk
					   : USB32DEV_EPM_IEPM_ENDPOINT_SOCKET_FLUSH_Msk);
			k_busy_wait(1);
			*epm = value;
		}
		(void)Cy_USBSS_Cal_EndpSetClearNrdy(&data->ss, idx, dir, false);
	}

	if (fx20_ep_state(dev, addr)->queued != 0U) {
		ring_empty(dev, cfg);
	}
}

/* Blocks of the retry buffer, which the controller keeps a sent packet in */
static int retry_alloc(struct udc_fx20_data *data, struct fx20_ep *ep, const uint32_t blocks)
{
	const uint64_t mask = BIT64_MASK(blocks);

	for (uint32_t at = 0U; at + blocks <= RETRY_BLOCKS; at++) {
		if ((data->retry_used & (mask << at)) == 0U) {
			data->retry_used |= mask << at;
			ep->retry = blocks;
			ep->retry_at = at;
			return 0;
		}
	}

	return -ENOMEM;
}

static void retry_free(struct udc_fx20_data *data, struct fx20_ep *ep)
{
	if (ep->retry != 0U) {
		data->retry_used &= ~(BIT64_MASK(ep->retry) << ep->retry_at);
		ep->retry = 0U;
	}
}

/*
 * Configuring an endpoint that is in use resets it, and an IN endpoint may not
 * survive that. Marked unused first, it is only written.
 */
static cy_en_usb_cal_ret_code_t ep_config(struct udc_fx20_data *data,
					  const cy_stc_usb_endp_config_t ep)
{
	cy_en_usb_cal_ret_code_t ret;
	unsigned int key;

	if (ep.endpDirection == CY_USB_ENDP_DIR_IN) {
		data->ss.pProtBase->PROT_EPI_CS1[ep.endpNumber] &= ~USB32DEV_PROT_EPI_CS1_VALID_Msk;
	}

	/* Writes sequence numbers, as stalled_seq_restart() may from an interrupt */
	key = irq_lock();
	ret = Cy_USBSS_Cal_EndpConfig(&data->ss, ep);
	irq_unlock(key);

	return ret;
}

/*
 * Reset the endpoint's stream state machine. Nothing else does when streams are
 * configured, and without it the host's first transfer on them now and then
 * never ran.
 */
static void stream_reset(struct udc_fx20_data *data, const uint8_t addr)
{
	const uint32_t idx = USB_EP_GET_IDX(addr);
	USB32DEV_PROT_Type *prot = data->ss.pProtBase;
	volatile uint32_t *cs1 = USB_EP_DIR_IS_IN(addr) ? &prot->PROT_EPI_CS1[idx]
							: &prot->PROT_EPO_CS1[idx];

	BUILD_ASSERT(USB32DEV_PROT_EPI_CS1_EP_RESET_Msk == USB32DEV_PROT_EPO_CS1_EP_RESET_Msk);
	*cs1 |= USB32DEV_PROT_EPI_CS1_EP_RESET_Msk;
	k_busy_wait(1);
	*cs1 &= ~USB32DEV_PROT_EPI_CS1_EP_RESET_Msk;
}

int fx20_ss_ep_enable(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	const uint32_t idx = USB_EP_GET_IDX(cfg->addr);
	struct fx20_ep *state = fx20_ep_state(dev, cfg->addr);
	const uint8_t type = cfg->attributes & USB_EP_TRANSFER_TYPE_MASK;
	const cy_stc_usb_endp_config_t ep = {
		/* The controller layer numbers the types as USB does */
		.endpType = (cy_en_usb_endp_type_t)type,
		.endpDirection = cal_dir(cfg->addr),
		.valid = true,
		.endpNumber = idx,
		.maxPktSize = cfg->mps,
		.burstSize = cfg->ss_burst + 1U,
		.isoPkts = (cfg->ss_burst + 1U) * (cfg->ss_mult + 1U),
		.interval = cfg->interval,
		/* Maps stream 1 to the endpoint's socket and turns streams on */
		.streamID = cfg->ss_streams != 0U ? 1U : 0U,
	};
	const uint32_t streams = cfg->ss_streams != 0U ? BIT(cfg->ss_streams) : 0U;

	/* The sockets past the endpoints' serve one endpoint in each direction */
	for (uint32_t stream = 2U; stream <= streams; stream++) {
		const struct fx20_ep *sck = fx20_ep_state(dev, stream_sck(cfg->addr, stream));

		if (sck->stream != 0U && sck->owner != cfg->addr &&
		    udc_get_ep_cfg(dev, sck->owner)->stat.enabled) {
			LOG_ERR("ep 0x%02x: ep 0x%02x has the stream sockets", cfg->addr,
				sck->owner);
			return -EBUSY;
		}
	}

	if (type == USB_EP_TYPE_ISO && cfg->mps * ep.isoPkts > BUF_SIZE) {
		LOG_WRN("ep 0x%02x needs buffers in the buffer RAM: %u bytes per interval",
			cfg->addr, cfg->mps * ep.isoPkts);
	}

	if (ep_config(data, ep) != CY_USB_CAL_STATUS_SUCCESS) {
		return -EIO;
	}

	if (streams != 0U) {
		stream_reset(data, cfg->addr);
	}

	if (USB_EP_DIR_IS_IN(cfg->addr) && type == USB_EP_TYPE_BULK) {
		retry_free(data, state);
		if (retry_alloc(data, state, cfg->ss_burst + 1U) != 0) {
			LOG_ERR("No retry buffer left for ep 0x%02x", cfg->addr);
			return -ENOMEM;
		}
		Cy_USBSS_Cal_SetEndpRetryOffset(&data->ss, idx, state->retry_at << 8);
	}

	state->stream = streams != 0U ? 1U : 0U;
	state->owner = cfg->addr;
	state->busy = false;

	for (uint32_t stream = 2U; stream <= streams; stream++) {
		const uint8_t addr = stream_sck(cfg->addr, stream);
		const uint32_t num = USB_EP_GET_IDX(addr);
		struct fx20_ep *sck = fx20_ep_state(dev, addr);

		/* The endpoint memory needs the packet size for the socket too */
		if (USB_EP_DIR_IS_IN(addr)) {
			data->ss.pEpmBase->EEPM_ENDPOINT[num] = cfg->mps;
		} else {
			data->ss.pEpmBase->IEPM_ENDPOINT[num] = cfg->mps;
		}
		if (Cy_USBSS_Cal_EndpMapStream(&data->ss, idx, cal_dir(addr), stream, num) !=
		    CY_USB_CAL_STATUS_SUCCESS) {
			return -EIO;
		}
		sck->stream = stream;
		sck->owner = cfg->addr;
		sck->busy = false;
	}

	return 0;
}

int fx20_ss_ep_disable(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	const uint32_t idx = USB_EP_GET_IDX(cfg->addr);
	struct fx20_ep *state = fx20_ep_state(dev, cfg->addr);
	const cy_stc_usb_endp_config_t ep = {
		.endpType = (cy_en_usb_endp_type_t)(cfg->attributes & USB_EP_TRANSFER_TYPE_MASK),
		.endpDirection = cal_dir(cfg->addr),
		.valid = false,
		.endpNumber = idx,
		.maxPktSize = cfg->mps,
	};

	fx20_ss_ep_stop(dev, cfg->addr);
	if (state->stream != 0U) {
		const uint32_t scks = sockets_of(dev, cfg->addr);

		for (uint32_t i = 0U; i < NUM_SCKS; i++) {
			if ((scks & BIT(i)) == 0U) {
				continue;
			}
			(void)Cy_USBSS_Cal_EndpUnmapStream(&data->ss, idx, cal_dir(cfg->addr), i);
			fx20_ep_state(dev, (cfg->addr & USB_EP_DIR_MASK) | i)->stream = 0U;
		}
	}
	if (state->retry != 0U) {
		Cy_USBSS_Cal_SetEndpRetryOffset(&data->ss, idx, 0U);
		retry_free(data, state);
	}

	return ep_config(data, ep) == CY_USB_CAL_STATUS_SUCCESS ? 0 : -EIO;
}

int fx20_ss_ep_halt(const struct device *dev, struct udc_ep_config *const cfg, const bool halt)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	const uint32_t idx = USB_EP_GET_IDX(cfg->addr);
	const cy_en_usb_endp_dir_t dir = cal_dir(cfg->addr);
	unsigned int key;

	if (idx == 0U) {
		if (halt) {
			/* Ended after a moment, as USBFXStack does: no SETUP ends it */
			(void)Cy_USBSS_Cal_EndpSetClearStall(&data->ss, 0U, CY_USB_ENDP_DIR_IN,
							     true);
			k_msleep(1);
			(void)Cy_USBSS_Cal_EndpSetClearStall(&data->ss, 0U, CY_USB_ENDP_DIR_IN,
							     false);
		}
		return 0;
	}

	if (Cy_USBSS_Cal_EndpSetClearStall(&data->ss, idx, dir, halt) !=
	    CY_USB_CAL_STATUS_SUCCESS) {
		return -EIO;
	}
	cfg->stat.halted = halt;

	if (!halt) {
		/*
		 * An IN endpoint keeps what it holds, and its DMA stays as it
		 * is. Resetting it during a transfer leaves it unable to send,
		 * unless the controller's clock stops meanwhile, and that
		 * upsets the link: at 10 Gbit/s it soon failed altogether.
		 */
		if (dir == CY_USB_ENDP_DIR_OUT) {
			if (any_busy(dev, cfg->addr)) {
				/* Start the transfers again, from where their buffers stand */
				fx20_ss_ep_stop(dev, cfg->addr);
				udc_ep_set_busy(cfg, false);
			}
		}
		key = irq_lock();
		if (dir == CY_USB_ENDP_DIR_OUT) {
			Cy_USBSS_Cal_EndpReset(&data->ss, idx, dir);
		}
		/* The host starts the streams over, too */
		if (cfg->ss_streams != 0U) {
			stream_reset(data, cfg->addr);
		}
		(void)Cy_USBSS_Cal_SetSeqNum(&data->ss, idx, dir, 0U);
		irq_unlock(key);
		fx20_ss_ep_next(dev, cfg);
	}

	return 0;
}

uint8_t fx20_ss_address(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	uint8_t addr = 0U;

	(void)Cy_USBSS_Cal_GetDevAddress(&data->ss, &addr);

	return addr;
}

/* The link */

/*
 * The host's requests for U1 and U2 are rejected unless the policy says to
 * accept them. The controller layer sets both to reject at each control
 * transfer and after each entry, so the policy is applied again afterwards.
 * While the host sends Force_LinkPM_Accept, the controller layer accepts both.
 */
static void link_policy_apply(struct udc_fx20_data *data)
{
	uint32_t val;

	if (!data->speed_ss || data->ss.forceLPMAccept) {
		return;
	}

	val = data->u1_policy == UDC_SS_LINK_POLICY_ACCEPT && !data->lpm_held
		      ? USB32DEV_LNK_DEVICE_POWER_CONTROL_YES_U1_Msk
		      : USB32DEV_LNK_DEVICE_POWER_CONTROL_NO_U1_Msk;
	val |= data->u2_policy == UDC_SS_LINK_POLICY_ACCEPT && !data->lpm_held
		       ? USB32DEV_LNK_DEVICE_POWER_CONTROL_YES_U2_Msk
		       : USB32DEV_LNK_DEVICE_POWER_CONTROL_NO_U2_Msk;
	data->ss.pLinkBase->LNK_DEVICE_POWER_CONTROL = val;
}

/* Told from a work item, so that a busy link cannot fill the stack's queue */
static uint32_t link_state(const struct udc_fx20_data *data)
{
	return data->ss.pLinkBase->LNK_LTSSM_STATE & USB32DEV_LNK_LTSSM_STATE_LTSSM_STATE_Msk;
}

/*
 * Called before an endpoint is armed, with the driver locked. The controller
 * loses the ERDY that tells the host an endpoint has become ready if the link
 * is in U1 or U2 then, and the transfer never happens. So U1 and U2 are
 * rejected while data moves, and a link that is already there is brought back
 * to U0 first.
 */
static void link_hold(struct udc_fx20_data *data)
{
	unsigned int key;
	uint32_t state;

	if (!data->speed_ss) {
		return;
	}

	if (data->u1_policy == UDC_SS_LINK_POLICY_ACCEPT ||
	    data->u2_policy == UDC_SS_LINK_POLICY_ACCEPT) {
		data->lpm_traffic = k_uptime_get_32();
		if (!data->lpm_held) {
			data->lpm_held = true;
			link_policy_apply(data);
			(void)k_work_schedule(&data->lpm_work, K_MSEC(LPM_HOLD_MS));
			k_busy_wait(LPM_ENTRY_US);
		}
	}

	/* The host or this device may have put the link there before */
	state = link_state(data);
	if (state == CY_USBSS_LNK_STATE_U1 || state == CY_USBSS_LNK_STATE_U2) {
		key = irq_lock();
		(void)Cy_USBSS_Cal_SetLinkPowerState(&data->ss, CY_USBSS_LPM_U0);
		irq_unlock(key);
	} else if (state < CY_USBSS_LNK_STATE_RECOV_ACT || state > CY_USBSS_LNK_STATE_RECOV_IDLE) {
		return;
	}

	if (!WAIT_FOR(link_state(data) == CY_USBSS_LNK_STATE_U0, LPM_EXIT_US, k_busy_wait(1))) {
		LOG_WRN("Link not back in U0, LTSSM 0x%02x", link_state(data));
	}
}

/* Accept U1 and U2 again, once no transfer has been armed for a while */
static void lpm_work(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct udc_fx20_data *data = CONTAINER_OF(dwork, struct udc_fx20_data, lpm_work);
	uint32_t idle;

	udc_lock_internal(data->dev, K_FOREVER);

	if (data->lpm_held) {
		idle = k_uptime_get_32() - data->lpm_traffic;
		if (idle < LPM_HOLD_MS) {
			(void)k_work_schedule(dwork, K_MSEC(LPM_HOLD_MS - idle));
		} else {
			data->lpm_held = false;
			link_policy_apply(data);
		}
	}

	udc_unlock_internal(data->dev);
}

static void link_work(struct k_work *work)
{
	struct udc_fx20_data *data = CONTAINER_OF(work, struct udc_fx20_data, link_work);
	uint8_t state;

	switch (data->ss.lastLinkState) {
	case CY_USBSS_LNK_STATE_U0:
		state = UDC_SS_LINK_U0;
		break;
	case CY_USBSS_LNK_STATE_U1:
		state = UDC_SS_LINK_U1;
		break;
	case CY_USBSS_LNK_STATE_U2:
		state = UDC_SS_LINK_U2;
		break;
	default:
		return;
	}

	if (data->speed_ss && state != data->ss_link) {
		data->ss_link = state;
		(void)udc_submit_event(data->dev, UDC_EVT_SS_LINK_STATE, state);
	}
}

int fx20_ss_link_policy(const struct device *dev, const enum udc_ss_link_policy u1,
			const enum udc_ss_link_policy u2)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	unsigned int key = irq_lock();

	data->u1_policy = u1;
	data->u2_policy = u2;
	link_policy_apply(data);
	irq_unlock(key);

	return 0;
}

int fx20_ss_link_request(const struct device *dev, const enum udc_ss_link_state state)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	static const cy_en_usbss_lnk_power_mode_t mode[] = {
		[UDC_SS_LINK_U0] = CY_USBSS_LPM_U0,
		[UDC_SS_LINK_U1] = CY_USBSS_LPM_U1,
		[UDC_SS_LINK_U2] = CY_USBSS_LPM_U2,
	};
	unsigned int key;
	uint32_t now;
	int ret = 0;

	if (!data->speed_ss) {
		return -EPERM;
	}

	key = irq_lock();
	now = data->ss.pLinkBase->LNK_LTSSM_STATE & USB32DEV_LNK_LTSSM_STATE_LTSSM_STATE_Msk;
	/* Out of U1 or U2 to U0, or from U0 into one of them */
	if (state == UDC_SS_LINK_U0 && now == CY_USBSS_LNK_STATE_U0) {
		ret = 0;
	} else if ((state == UDC_SS_LINK_U0
			    ? (now != CY_USBSS_LNK_STATE_U1 && now != CY_USBSS_LNK_STATE_U2)
			    : now != CY_USBSS_LNK_STATE_U0) ||
		   Cy_USBSS_Cal_SetLinkPowerState(&data->ss, mode[state]) !=
			   CY_USB_CAL_STATUS_SUCCESS) {
		ret = -EBUSY;
	}
	irq_unlock(key);

	return ret;
}

/*
 * Give the receivers back the settings they have when the host starts the exit
 * from U3. For an exit the device starts, the library takes their clock
 * recovery from the hardware, and gives it back only once the link is in U0,
 * which it may not reach without it.
 */
static void rx_restore(struct udc_fx20_data *data)
{
	USB32DEV_Type *base = data->ss.regBase;
	const unsigned int lanes = data->ss.dualLaneEnabled ? 2U : 1U;

	for (unsigned int i = 0U; i < lanes; i++) {
		USB32DEV_PHYSS_USB40PHY_RX_Type *rx =
			&base->USB32DEV_PHYSS.USB40PHY[data->ss.activePhyIdx ^ i].USB40PHY_RX;

		rx->RX_HDWR_ENABLE |= USB32DEV_PHYSS_USB40PHY_RX_HDWR_ENABLE_CDR_HDWR_ENABLE_Msk;
		rx->RX_LD_CFG =
			(rx->RX_LD_CFG & ~USB32DEV_PHYSS_USB40PHY_RX_LD_CFG_FD_OVRD_Msk) |
			(2UL << USB32DEV_PHYSS_USB40PHY_RX_LD_CFG_FD_OVRD_Pos);
	}
}

/* Bring the link to U0 from U1, U2 or U3, and wait until it is there */
static int link_u0(struct udc_fx20_data *data)
{
	const bool from_u3 = link_state(data) == CY_USBSS_LNK_STATE_U3;
	cy_en_usb_cal_ret_code_t ret;

	/*
	 * After an exit from U3, the library's handler of the PHY's power state
	 * change forces the link to U0 once the exit signalling is over. For an
	 * exit the device started, the link is then still in Recovery with the
	 * host, skips a step and drops. Keep the handler out, and restore the
	 * receivers here.
	 */
	if (from_u3) {
		data->ss.uxExitActive = false;
	}

	ret = Cy_USBSS_Cal_SetLinkPowerState(&data->ss, CY_USBSS_LPM_U0);
	if (ret != CY_USB_CAL_STATUS_SUCCESS) {
		return -EIO;
	}

	if (from_u3) {
		rx_restore(data);
	}

	if (!WAIT_FOR(link_state(data) == CY_USBSS_LNK_STATE_U0, LINK_U0_TIMEOUT_US,
		      k_busy_wait(10))) {
		LOG_ERR("No U0, LTSSM 0x%02x", link_state(data));
		return -EIO;
	}

	/* The library reports no resume for an exit the device started */
	if (from_u3 && udc_is_suspended(data->dev)) {
		udc_set_suspended(data->dev, false);
		udc_submit_event(data->dev, UDC_EVT_RESUME, 0);
	}

	return 0;
}

int fx20_ss_wakeup(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	if (link_state(data) != CY_USBSS_LNK_STATE_U3) {
		return -ENOTSUP;
	}

	return link_u0(data);
}

/*
 * Function Wake device notification, the transaction packet as the library's
 * Cy_USBD_SendSSDeviceNotification builds it. The controller layer adds the
 * device address and waits until the packet is out.
 */
int fx20_ss_function_wake(const struct device *dev, const uint8_t iface)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	uint32_t tp[3] = {
		CY_USBSS_PKT_TYPE_TP,
		CY_USBSS_TP_SUBTYPE_NOTICE | (NOTIF_FUNCTION_WAKE << 4) | ((uint32_t)iface << 8),
		0U,
	};
	unsigned int key;
	int ret;

	if (!data->speed_ss) {
		return -ENOTSUP;
	}

	ret = link_u0(data);
	if (ret != 0) {
		return ret;
	}

	key = irq_lock();
	Cy_USBSS_Cal_ProtSendTp(&data->ss, tp);
	irq_unlock(key);

	return 0;
}

static void bus_reset(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	struct fx20_ep *ep0_in = fx20_ep_state(dev, USB_CONTROL_EP_IN);
	const cy_stc_usb_endp_config_t ep0 = {
		.endpType = CY_USB_ENDP_TYPE_CTRL,
		.endpDirection = CY_USB_ENDP_DIR_IN,
		.valid = true,
		.maxPktSize = EP0_MPS_SS,
	};

	if (udc_is_suspended(dev)) {
		udc_set_suspended(dev, false);
	}

	for (unsigned int i = 0; i < NUM_EPS; i++) {
		fx20_ss_ep_stop(dev, i);
		fx20_ss_ep_stop(dev, USB_EP_DIR_IN | i);
		/* The stack disables its endpoints after the reset event */
		fx20_ep_state(dev, USB_EP_DIR_IN | i)->retry = 0U;
	}
	data->retry_used = 0U;

	(void)Cy_USBSS_Cal_EndpConfig(&data->ss, ep0);
	(void)retry_alloc(data, ep0_in, 1U);
	Cy_USBSS_Cal_SetEndpRetryOffset(&data->ss, 0U, ep0_in->retry_at << 8);
	Cy_USBSS_Cal_EndpReset(&data->ss, 0U, CY_USB_ENDP_DIR_IN);
	/*
	 * A reset in the middle of a transfer can leave the endpoint memory
	 * stuck while it reads as empty: then nothing is sent any more, endpoint
	 * 0 included. Flush it regardless, as Infineon's Cy_USBD_FlushEndpAll()
	 * does.
	 */
	(void)Cy_USBSS_Cal_FlushEPM(&data->ss, true);
	udc_ep_set_busy(udc_get_ep_cfg(dev, USB_CONTROL_EP_OUT), false);
	udc_ep_set_busy(udc_get_ep_cfg(dev, USB_CONTROL_EP_IN), false);

	data->speed_ss = true;
	data->speed_hs = false;
	data->addr_pending = false;
	data->ss_link = UDC_SS_LINK_U0;
	data->lpm_held = false;
	link_policy_apply(data);
	/*
	 * Told at once: the speed is known. The stack handles finished transfers,
	 * a SETUP packet among them, ahead of other events, so a reset reported
	 * together with SET_ADDRESS would undo the address.
	 */
	(void)udc_submit_event(dev, UDC_EVT_RESET, 0);
}

/*
 * Cy_USBSS_Cal_Init sets its delay timer to count down, which starts from where
 * the last delay left the counter: the first delay ends at once, and each later
 * one lasts as long as the one before it. Too short a wake signal loses the link
 * on resume from U3. Count up instead. Cy_USBSS_Cal_DisConnect takes the timer
 * apart, so this is needed before each connect.
 */
static void ss_timer_init(void)
{
	const cy_stc_tcpwm_counter_config_t cfg = {
		.runMode = CY_TCPWM_COUNTER_ONESHOT,
		.countDirection = CY_TCPWM_COUNTER_COUNT_UP,
		.compareOrCapture = CY_TCPWM_COUNTER_MODE_COMPARE,
		.interruptSources = CY_TCPWM_INT_ON_TC,
		.countInputMode = CY_TCPWM_INPUT_LEVEL,
		.countInput = CY_TCPWM_INPUT_1,
	};

	(void)Cy_TCPWM_Counter_Init(TCPWM0, CY_USBSS_CAL_TCPWM_INDEX, &cfg);
}

static void ss_connect(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	ss_timer_init();

	/* The order of USBFXStack's Cy_USBD_ConnectSsDevice */
	(void)Cy_USBSS_Cal_EnableEndp(&data->ss, 0U, CY_USB_ENDP_DIR_OUT, true);
	(void)Cy_USBSS_Cal_EnableEndp(&data->ss, 0U, CY_USB_ENDP_DIR_IN, true);
	(void)Cy_USBSS_Cal_EnableLinkIntr(&data->ss, true);
	(void)Cy_USBSS_Cal_EnableProtIntr(&data->ss, true);
	(void)Cy_USBSS_Cal_EnableMainIntr(&data->ss, true);
	/* Ask for the most: the link trains down to what the port and cable do */
	if (Cy_USBSS_Cal_Connect(&data->ss, udc_caps(dev).ssp ? CY_USBD_USB_DEV_SS_GEN2X2
							      : CY_USBD_USB_DEV_SS_GEN1) !=
	    CY_USB_CAL_STATUS_SUCCESS) {
		LOG_ERR("Failed to connect SuperSpeed");
	}
	Cy_USBSS_Cal_ITPIntrUpdate(&data->ss, IS_ENABLED(CONFIG_UDC_ENABLE_SOF));
	data->ss_connected = true;
}

void fx20_ss_start(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	data->ss_fails = 0U;
	data->ss_retry = false;
	ss_connect(dev);
}

/*
 * The host talks USB 2.0 to us after a failure: as the FX3 driver and USBFXStack
 * do, try SuperSpeed again at its next bus reset, with USB 2.0 kept up until a
 * link is there.
 */
void fx20_ss_usb2_setup(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	if (!data->ss_connected && data->ss_fails > 0U && data->ss_fails < SS_TRIES) {
		data->ss_retry = true;
	}
}

void fx20_ss_usb2_reset(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	if (data->ss_retry && !data->ss_connected) {
		data->ss_retry = false;
		k_timer_start(&data->ss_timer, SS_TRY_DELAY, K_NO_WAIT);
	}
}

static void try_timer(struct k_timer *timer)
{
	const struct fx20_msg msg = {.type = MSG_SS_TRY};

	fx20_post_msg(udc_get_private(k_timer_user_data_get(timer)), &msg);
}

void fx20_ss_disconnect(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	k_timer_stop(&data->ss_timer);
	if (!data->ss_connected) {
		return;
	}

	(void)Cy_USBSS_Cal_EnableLinkIntr(&data->ss, false);
	(void)Cy_USBSS_Cal_DisConnect(&data->ss);
	(void)Cy_USBSS_Cal_EnableProtIntr(&data->ss, false);
	(void)Cy_USBSS_Cal_EnableMainIntr(&data->ss, false);
	/* After a failed retry the endpoints are busy at USB 2.0: leave them */
	if (data->speed_ss) {
		for (unsigned int i = 0; i < NUM_EPS; i++) {
			fx20_ss_ep_stop(dev, i);
			fx20_ss_ep_stop(dev, USB_EP_DIR_IN | i);
		}
		udc_ep_set_busy(udc_get_ep_cfg(dev, USB_CONTROL_EP_OUT), false);
		udc_ep_set_busy(udc_get_ep_cfg(dev, USB_CONTROL_EP_IN), false);
		data->speed_ss = false;
	}
	(void)Cy_USBSS_Cal_FlushAllEndpSocket(&data->ss);
	Cy_USBSS_Cal_EndpReset(&data->ss, 0U, CY_USB_ENDP_DIR_OUT);

	data->ss_connected = false;
}

static void handle_dma(const struct device *dev, const uint32_t dat[2])
{
	const uint8_t addr = dat[0];

	if (fx20_ep_state(dev, addr)->seq != (uint8_t)dat[1]) {
		return; /* the transfer was aborted meanwhile */
	}
	if ((dat[1] >> 8) == CY_HBDMA_SOCK_CONSUME_EVT) {
		ring_done(dev, udc_get_ep_cfg(dev, addr));
		return;
	}
	if ((dat[1] >> 8) != CY_HBDMA_SOCK_XFERDONE_EVT) {
		LOG_ERR("DMA error on ep 0x%02x", addr);
		return;
	}

	LOG_DBG("DMA done on ep 0x%02x", addr);
	ep_done(dev, addr);
}

void fx20_ss_msg(const struct device *dev, const struct fx20_msg *msg)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	switch (msg->type) {
	case MSG_SS_TRY:
		if (udc_is_enabled(dev) && !data->ss_connected) {
			LOG_INF("Trying SuperSpeed again");
			ss_connect(dev);
		}
		break;
	case MSG_SS_DMA:
		handle_dma(dev, msg->data);
		break;
	case CY_USBSS_CAL_MSG_LNK_CONNECT:
		if (data->hs_connected) {
			fx20_hs_disconnect(dev);
		}
		bus_reset(dev);
		break;
	case CY_USBSS_CAL_MSG_LNK_RESET:
		/* A retry, with USB 2.0 up, has no link to reset until it connects */
		if (data->speed_ss || !data->hs_connected) {
			bus_reset(dev);
		}
		break;
	case CY_USB_CAL_MSG_PROT_SUTOK:
		fx20_handle_setup(dev, msg->data);
		break;
	case CY_USB_CAL_MSG_STATUS_STAGE:
		link_policy_apply(data);
		break;
	case CY_USBSS_CAL_MSG_PORT_CONFIGURED:
		data->ss_fails = 0U;
		/* As USBFXStack: the adapter sends slower at 5 Gbps per lane */
		Cy_HBDma_SetUsbEgressAdapterDelay(&data->hbdma, data->ss.gen2Enabled ? 0U : 3U);
		LOG_INF("SuperSpeed link up: Gen %ux%u", data->ss.gen2Enabled ? 2U : 1U,
			data->ss.dualLaneEnabled ? 2U : 1U);
		break;
	case CY_USBSS_CAL_MSG_LNK_COMPLIANCE:
		/* The port did not answer the first link training */
		if (IS_ENABLED(CONFIG_UDC_INFINEON_FX20_SS_COMPLIANCE)) {
			(void)Cy_USBSS_Cal_EnterLinkCompliance(&data->ss);
			break;
		}
		__fallthrough;
	case CY_USBSS_CAL_MSG_LNK_DISCONNECT:
	case CY_USB_CAL_MSG_PROT_HOST_ERR:
	case CY_USB_CAL_MSG_PROT_TIMEOUT_PORT_CAP:
	case CY_USB_CAL_MSG_PROT_TIMEOUT_PORT_CFG:
		if (data->ss_connected) {
			data->ss_fails++;
			LOG_WRN("No SuperSpeed link (event %u), %u in a row", msg->type,
				data->ss_fails);
			fx20_ss_disconnect(dev);
			/* Still on after a retry */
			if (!data->hs_connected) {
				fx20_hs_connect(dev);
			}
		}
		break;
	case CY_USBSS_CAL_MSG_USB3_U3_SUSPEND:
		if (!udc_is_suspended(dev)) {
			udc_set_suspended(dev, true);
			udc_submit_event(dev, UDC_EVT_SUSPEND, 0);
		}
		break;
	case CY_USBSS_CAL_MSG_USB3_U0_RESUME:
		if (udc_is_suspended(dev)) {
			udc_set_suspended(dev, false);
			udc_submit_event(dev, UDC_EVT_RESUME, 0);
		}
		break;
	default:
		LOG_DBG("message %u", msg->type);
		break;
	}
}

/* Interrupts */

/*
 * A halted endpoint stalls a packet only if it has the expected sequence number.
 * A STALL makes the host start again at 0, so the next packet would be dropped
 * without an answer. The controller reports that: start at 0 too, and the
 * host's retry is stalled.
 */
static void stalled_seq_restart(struct udc_fx20_data *data)
{
	USB32DEV_PROT_Type *prot = data->ss.pProtBase;
	const uint32_t pending = prot->PROT_EP_INTR_MASKED;

	/* The IN endpoints are in the lower half, the OUT endpoints in the upper */
	for (uint32_t idx = 1U; idx < 16U; idx++) {
		if ((pending & BIT(idx)) != 0U &&
		    (prot->PROT_EPI_CS1[idx] & USB32DEV_PROT_EPI_CS1_STALL_Msk) != 0U &&
		    (prot->PROT_EPI_INTR[idx] & USB32DEV_PROT_EPI_INTR_OOSERR_Msk) != 0U) {
			(void)Cy_USBSS_Cal_SetSeqNum(&data->ss, idx, CY_USB_ENDP_DIR_IN, 0U);
		}
		if ((pending & BIT(16U + idx)) != 0U &&
		    (prot->PROT_EPO_CS1[idx] & USB32DEV_PROT_EPO_CS1_STALL_Msk) != 0U &&
		    (prot->PROT_EPO_INTR[idx] & USB32DEV_PROT_EPO_INTR_OOSERR_Msk) != 0U) {
			(void)Cy_USBSS_Cal_SetSeqNum(&data->ss, idx, CY_USB_ENDP_DIR_OUT, 0U);
		}
	}
}

static void link_isr(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	/* Before the library's handler clears what this looks at */
	stalled_seq_restart(data);
	(void)Cy_USBSS_Cal_IntrHandler(&data->ss);

	if (data->ss.lastLinkState != data->link_seen) {
		data->link_seen = data->ss.lastLinkState;
		if (data->link_seen == CY_USBSS_LNK_STATE_U0) {
			link_policy_apply(data);
		}
		k_work_submit(&data->link_work);
	}
}

static void wakeup_isr(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	Cy_USBSS_Cal_WakeupIntrHandler(&data->ss);
}

static void timer_isr(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	Cy_USBSS_Cal_TimerISR(&data->ss);
}

static void ingress_isr(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	(void)Cy_HBDma_HandleInterrupts(&data->hbdma, CY_HBDMA_ADAP_USB_IN);
}

static void egress_isr(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	(void)Cy_HBDma_HandleInterrupts(&data->hbdma, CY_HBDMA_ADAP_USB_EG);
}

/* The SuperSpeed interrupts follow the controller's and the DataWire's */
#define SS_IRQ(n, isr)                                                                             \
	IRQ_CONNECT(DT_INST_IRQ_BY_IDX(0, n, irq), DT_INST_IRQ_BY_IDX(0, n, priority), isr,        \
		    DEVICE_DT_INST_GET(0), 0);                                                     \
	irq_enable(DT_INST_IRQ_BY_IDX(0, n, irq))

static void irq_config(void)
{
	SS_IRQ(17, link_isr);
	SS_IRQ(18, wakeup_isr);
	SS_IRQ(19, ingress_isr);
	SS_IRQ(20, egress_isr);
	SS_IRQ(21, timer_isr);
}

int fx20_ss_init(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	/* 1 MHz for the PHYs' ADC, without which the CAL waits for ever */
	(void)Cy_SysClk_PeriphSetDivider(CY_SYSCLK_DIV_16_BIT, SAR_DIV,
					 Cy_SysClk_ClkPeriGetFrequency() / MHZ(1) - 1U);
	(void)Cy_SysClk_PeriphEnableDivider(CY_SYSCLK_DIV_16_BIT, SAR_DIV);
	k_busy_wait(10);
	(void)Cy_SysClk_PeriphAssignDivider(PCLK_LVDS2USB32SS_CLOCK_SAR, CY_SYSCLK_DIV_16_BIT,
					    SAR_DIV);

	data->ss.regBase = USB32DEV;
	if (Cy_USBSS_Cal_Init(&data->ss, (void *)dev, fx20_cal_msg) != CY_USB_CAL_STATUS_SUCCESS) {
		return -EIO;
	}

	if (Cy_HBDma_Init(NULL, USB32DEV, &data->hbdma, 0U, 0U) != CY_HBDMA_SUCCESS) {
		return -EIO;
	}
	Cy_HBDma_SetInterruptCallback(&data->hbdma, dma_event, (void *)dev);
	/* As Cy_HBDma_Init sets the DMA up: the first silicon counts otherwise */
	data->en_64k = Cy_SysLib_GetDeviceRevision() != 0x11U;

	irq_config();
	k_timer_init(&data->ss_timer, try_timer, NULL);
	k_work_init(&data->link_work, link_work);
	k_work_init_delayable(&data->lpm_work, lpm_work);
	k_timer_user_data_set(&data->ss_timer, (void *)dev);

	return 0;
}
