/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon EZ-USB FX3 USB 2.0 device controller (UIB device function).
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F): 6.4 and 6.7
 * (USB 2.0 device), 10.9-10.13 (UIB registers), 5.5 and 10.25 (DMA
 * sockets). GCTL_CONTROL's bits and the order of the bring-up steps are
 * from the FX3 SDK's boot firmware (cyfx3usb.c) and register headers;
 * the SDK's library-only PHY tuning (CyFx3Usb2PhySetup) is not done.
 *
 * Endpoint data moves through DMA: endpoint n IN is socket n of the UIB
 * (egress) adapter, endpoint n OUT socket n of the UIBIN (ingress)
 * adapter. Each request is one DMA buffer, which the controller splits
 * into packets. EP0 starts one buffer at a time. A data endpoint's
 * socket runs over a circular chain of CONFIG_UDC_INFINEON_FX3_DESCRIPTORS
 * descriptors and is not stopped between requests: a request is handed
 * over by filling the next descriptor and sending the socket an event,
 * and completed when the descriptor is written back (TRM 5.6.1). The next
 * request is then ready while one is on the bus, which isochronous
 * endpoints need at high speed (one packet per 125 us microframe).
 *
 * Control transfers: on a SETUP packet (DEV_CTL_INTR.SUDAV) the
 * controller NAKs the data and status stages until DEV_CS.SETUP_CLR_BUSY
 * is set. The driver sets it when the stack queues the data or status
 * stage, or the stall. The status stage after Data IN is done by the
 * controller (out_ack). SET_ADDRESS is handled entirely by the controller
 * and never reported (TRM 6.7.9, DEV_CTL_INTR.SUTOK); the driver sees the
 * new DEV_CS.DEVICEADDR at the next SETUP and first hands the stack an
 * equivalent SET_ADDRESS request, whose status stage it then completes.
 *
 * Bulk and interrupt endpoints 1-15: enabling one sets its packet size
 * in the endpoint memory, then type, payload and VALID in DEV_EPx_CS
 * (the SDK's order), and resets its data toggle through DEV_TOGGLE (TRM
 * 10.11.5), as also after a halt is cleared. An OUT buffer ends when it
 * is full or on a short packet.
 *
 * VBUS: GCTL_IOPOWER.VBUS shows it, and a change sets
 * GCTL_IOPOWER_INTR.VBUS (write 1 to clear), reported on the GCTL_POWER
 * interrupt when unmasked (TRM 10.4.7-10.4.9).
 *
 * Isochronous endpoints: ISOINPKS in DEV_EPx_CS is the number of packets
 * per microframe, more than one only on EP3 and EP7 (TRM 10.11.6, and
 * the SDK's CyU3PSetEpConfig), and 0 for other types, so interrupt
 * endpoints have one packet per microframe.
 *
 * Start of frame (DEV_CTL_INTR.SOF, every microframe at high speed) is
 * reported only with CONFIG_UDC_ENABLE_SOF.
 *
 * Not yet supported: remote wakeup, test modes, USB 3.0.
 */

#include "udc_common.h"

#include <string.h>
#include <zephyr/cache.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <fx3_dma.h>

LOG_MODULE_REGISTER(udc_infineon_fx3, CONFIG_UDC_DRIVER_LOG_LEVEL);

#define DT_DRV_COMPAT infineon_fx3_udc

/* GCTL (TRM 10.4; GCTL_CONTROL from the SDK's gctlaon_regs.h) */
#define GCTL_CONTROL               0xE0050000U
#define GCTL_CONTROL_ANALOG_SWITCH BIT(18) /* 1: D+/D- to the SWD pads */
#define GCTL_CONTROL_USB_POWER_EN  BIT(21) /* USB PHY regulators */
#define GCTL_IOPOWER               0xE0051030U
#define GCTL_IOPOWER_INTR          0xE0051034U
#define GCTL_IOPOWER_INTR_MASK     0xE0051038U
#define GCTL_IOPOWER_VBUS          BIT(10)
#define GCTL_UIB_CORE_CLK          0xE0052008U
#define UIB_CLK_EN                 BIT(31)
#define UIB_CLK_PCLK_SRC(x)        ((uint32_t)(x) << 2)
#define UIB_CLK_EPMCLK_SRC(x)      ((uint32_t)(x) << 0)
#define UIB_CLK_SRC_USB2_PHY       0U /* 480 MHz / 4 */
#define UIB_CLK_SRC_BUS            2U

/* UIB registers, offsets from the first reg range (TRM 10.9-10.13) */
#define UIB_INTR_MASK         0x0004U
#define UIB_INTR_DEV_EP       BIT(4)
#define UIB_INTR_DEV_CTL      BIT(5)
#define PHY_CLK_AND_TEST      0x1008U
#define PHY_DATABUS16_8       BIT(0)
#define PHY_VLOAD             BIT(4)
#define PHY_SUSPEND_N         BIT(29)
#define PHY_EN_SWITCH         BIT(31)
#define DEV_CS                0x1400U
#define DEV_CS_ADDR           GENMASK(22, 16)
#define DEV_CS_SETUP_CLR_BUSY BIT(26)
#define DEV_PWR_CS            0x1408U
#define DEV_PWR_DISCON        BIT(3)
#define DEV_PWR_HSM           BIT(7)
#define DEV_SETUPDAT0         0x140CU
#define DEV_SETUPDAT1         0x1410U
#define DEV_TOGGLE            0x1414U
#define TOGGLE_EP             GENMASK(3, 0)
#define TOGGLE_IO             BIT(4)
#define TOGGLE_R              BIT(5)
#define TOGGLE_VALID          BIT(8)
#define DEV_EPI_CS(n)         (0x1418U + 4U * (n))
#define DEV_EPI_XFER_CNT(n)   (0x1458U + 4U * (n))
#define DEV_EPO_CS(n)         (0x1498U + 4U * (n))
#define DEV_EPO_XFER_CNT(n)   (0x14D8U + 4U * (n))
#define EP_PAYLOAD            GENMASK(9, 0)
#define EP_TYPE               GENMASK(11, 10)
#define EP_ISOINPKS           GENMASK(13, 12)
#define EP_VALID              BIT(14)
#define EP_STALL              BIT(16)
#define DEV_CTL_INTR_MASK     0x1518U
#define DEV_CTL_INTR          0x151CU
#define CTL_SOF               BIT(1)
#define CTL_SUSP              BIT(2)
#define CTL_URESET            BIT(3)
#define CTL_HSGRANT           BIT(4)
#define CTL_SUDAV             BIT(6)
#define CTL_URESUME           BIT(8)
#define DEV_EP_INTR_MASK      0x1520U
#define DEV_EP_INTR           0x1524U
#define OTG_CTRL              0x180CU
#define OTG_DEV_ENABLE        BIT(13)
#define IEPM_CS               0x1C04U
#define IEPM_EPM_FLUSH        BIT(28)
#define IEPM_EPM_MUX_RESET    BIT(29)
#define EEPM_ENDPOINT(n)      (0x1C40U + 4U * (n))
#define IEPM_ENDPOINT(n)      (0x1C80U + 4U * (n))
#define EPM_SOCKET_FLUSH      BIT(31)
#define EHCI_PORTSC           0x2074U
#define PORTSC_WKOC_E         BIT(22)
#define UIB_POWER             0x7F04U
#define UIB_POWER_ACTIVE      BIT(0)
#define UIB_POWER_RESETN      BIT(31)

/* DMA sockets: offsets from either reg range */
#define SCK_BASE        0x8000U
#define SCK_GLOBAL_INTR 0xFF00U

#define EP0_MPS     64U
#define NUM_EPS_MAX 16U
#define RING        CONFIG_UDC_INFINEON_FX3_DESCRIPTORS

#define DEV_CTL_EVENTS                                                                             \
	(CTL_SUSP | CTL_URESET | CTL_HSGRANT | CTL_SUDAV | CTL_URESUME |                           \
	 (IS_ENABLED(CONFIG_UDC_ENABLE_SOF) ? CTL_SOF : 0U))

/* Thread events */
enum {
	EVT_SETUP = BIT(0),
	EVT_RESET = BIT(1),
	EVT_SUSPEND = BIT(2),
	EVT_RESUME = BIT(3),
	EVT_HSGRANT = BIT(4),
	EVT_EP = BIT(5), /* see ep_queued, ep_done and ep_err */
	EVT_VBUS = BIT(6),
};

#define EVT_ALL GENMASK(6, 0)

struct udc_fx3_config {
	uintptr_t uib;
	uintptr_t uibin;
	size_t num_of_eps;
	struct udc_ep_config *ep_cfg_in;
	struct udc_ep_config *ep_cfg_out;
	void (*irq_config)(void);
	unsigned int irq[3]; /* USB_DMA, USB_CORE, GCTL_POWER */
	void (*make_thread)(const struct device *dev);
	bool hs;
};

/*
 * A data endpoint's socket runs over a circular chain of descriptors and is
 * never stopped between requests (TRM 5.6.1): a request is handed over by
 * filling the next descriptor and sending the socket an event, so that up
 * to RING requests are in the hardware at once.
 */
struct udc_fx3_ring {
	uint16_t dscr[RING];
	/* Request of each slot; NULL for the data part of an IN with a ZLP */
	struct net_buf *buf[RING];
	uint8_t head;  /* next slot to fill */
	uint8_t tail;  /* oldest slot in the hardware */
	uint8_t count; /* slots in the hardware */
};

struct udc_fx3_data {
	struct k_thread thread_data;
	struct k_event events;
	/* SETUP packet copied by the interrupt, valid with EVT_SETUP */
	uint32_t setup[2];
	/*
	 * Per endpoint, bit n for OUT n and bit 16 + n for IN n: a request
	 * was queued, the socket finished its buffer, the socket failed.
	 */
	atomic_t ep_queued;
	atomic_t ep_done;
	atomic_t ep_err;
	/* EP0's DMA descriptors, [0] OUT, [1] IN */
	uint16_t ep0_dscr[2];
	/* The data endpoints' rings, [0] OUT, [1] IN; index 0 unused */
	struct udc_fx3_ring ring[2][NUM_EPS_MAX];
	uint8_t addr;
	bool speed_hs;
	bool setup_acked;
	/* The status stage of a SET_ADDRESS the controller did itself */
	bool fake_status;
	/* The SETUP packet waits until the stack has finished that one */
	bool setup_deferred;
	/* UDC_EVT_RESET waits for the bus speed */
	bool reset_pending;
	/* VBUS as last reported to the stack */
	bool vbus;
};

static inline uint32_t uib_rd(const struct device *dev, uint32_t off)
{
	const struct udc_fx3_config *config = dev->config;

	return sys_read32(config->uib + off);
}

static inline void uib_wr(const struct device *dev, uint32_t off, uint32_t val)
{
	const struct udc_fx3_config *config = dev->config;

	sys_write32(val, config->uib + off);
}

static inline void uib_set(const struct device *dev, uint32_t off, uint32_t bits)
{
	uib_wr(dev, off, uib_rd(dev, off) | bits);
}

static inline void uib_clr(const struct device *dev, uint32_t off, uint32_t bits)
{
	uib_wr(dev, off, uib_rd(dev, off) & ~bits);
}

static inline uint32_t ep_bit(uint8_t ep)
{
	return USB_EP_DIR_IS_IN(ep) ? BIT(16U + USB_EP_GET_IDX(ep)) : BIT(USB_EP_GET_IDX(ep));
}

static inline uint8_t bit_ep(unsigned int bit)
{
	return (bit >= 16U) ? (USB_EP_DIR_IN | (bit - 16U)) : (USB_EP_DIR_OUT | bit);
}

static inline uint16_t ep0_dscr(const struct device *dev, uint8_t ep)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	return priv->ep0_dscr[USB_EP_DIR_IS_IN(ep) ? 1 : 0];
}

static inline struct udc_fx3_ring *ep_ring(const struct device *dev, uint8_t ep)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	return &priv->ring[USB_EP_DIR_IS_IN(ep) ? 1 : 0][USB_EP_GET_IDX(ep)];
}

static inline uint32_t ep_cs(uint8_t ep)
{
	return USB_EP_DIR_IS_IN(ep) ? DEV_EPI_CS(USB_EP_GET_IDX(ep))
				    : DEV_EPO_CS(USB_EP_GET_IDX(ep));
}

static inline uintptr_t sck_base(const struct device *dev, uint8_t ep)
{
	const struct udc_fx3_config *config = dev->config;
	uintptr_t base = USB_EP_DIR_IS_IN(ep) ? config->uib : config->uibin;

	return base + SCK_BASE + FX3_SCK_STRIDE * USB_EP_GET_IDX(ep);
}

static void gctl_control_update(uint32_t clr, uint32_t set)
{
	unsigned int key = irq_lock();

	sys_write32((sys_read32(GCTL_CONTROL) & ~clr) | set, GCTL_CONTROL);
	irq_unlock(key);
}

/* Change the UIB clock sources: stop the clock, switch, restart. */
static void uib_clock_set(uint32_t pclk, uint32_t epmclk)
{
	uint32_t val = UIB_CLK_PCLK_SRC(pclk) | UIB_CLK_EPMCLK_SRC(epmclk);

	sys_write32(sys_read32(GCTL_UIB_CORE_CLK) & ~UIB_CLK_EN, GCTL_UIB_CORE_CLK);
	k_busy_wait(1);
	sys_write32(val, GCTL_UIB_CORE_CLK);
	sys_write32(val | UIB_CLK_EN, GCTL_UIB_CORE_CLK);
	k_busy_wait(1);
}

/* Stop an endpoint's socket and drop what is in it. */
static void udc_fx3_sck_reset(const struct device *dev, uint8_t ep)
{
	uintptr_t sck = sck_base(dev, ep);

	(void)fx3_dma_sck_disable(sck);
	sys_write32(FX3_SCK_INTR_ALL, sck + FX3_SCK_INTR);
	if (USB_EP_DIR_IS_IN(ep) || (USB_EP_GET_IDX(ep) != 0U)) {
		uint32_t off = USB_EP_DIR_IS_IN(ep) ? EEPM_ENDPOINT(USB_EP_GET_IDX(ep))
						    : IEPM_ENDPOINT(USB_EP_GET_IDX(ep));

		uib_set(dev, off, EPM_SOCKET_FLUSH);
		k_busy_wait(10);
		uib_clr(dev, off, EPM_SOCKET_FLUSH);
	}
}

/* Start one DMA buffer on EP0's socket. */
static int udc_fx3_sck_start(const struct device *dev, uint8_t ep, void *buf, size_t size,
			     size_t len)
{
	uint16_t dscr = ep0_dscr(dev, ep);
	uintptr_t sck = sck_base(dev, ep);
	uint8_t idx = USB_EP_GET_IDX(ep);
	bool in = USB_EP_DIR_IS_IN(ep);
	uint32_t bufsize = MAX(ROUND_UP(size, 16U), 16U);
	struct fx3_dma_dscr *d;

	if ((bufsize > FX3_DMA_BUFFER_MAX) || ((uintptr_t)buf % 16U != 0U)) {
		return -EINVAL;
	}

	if (in) {
		(void)sys_cache_data_flush_range(buf, size);
	} else {
		(void)sys_cache_data_invd_range(buf, bufsize);
	}

	if (fx3_dma_sck_disable(sck) != 0) {
		return -EBUSY;
	}
	sys_write32(FX3_SCK_STATUS_DEFAULT | FX3_SCK_STATUS_UNIT, sck + FX3_SCK_STATUS);
	sys_write32(FX3_SCK_INTR_ALL, sck + FX3_SCK_INTR);
	sys_write32(FX3_SCK_INTR_ERROR |
			    (in ? FX3_SCK_INTR_CONSUME_EVENT : FX3_SCK_INTR_PRODUCE_EVENT),
		    sck + FX3_SCK_INTR_MASK);
	sys_write32(dscr, sck + FX3_SCK_DSCR);
	sys_write32(1U, sck + FX3_SCK_SIZE); /* one buffer */
	sys_write32(0U, sck + FX3_SCK_COUNT);

	d = fx3_dma_dscr_get(dscr);
	d->buffer = (uint32_t)(uintptr_t)buf;
	if (in) {
		d->sync = FX3_DMA_SYNC_PROD(FX3_DMA_IP_CPU, 0U) | FX3_DMA_SYNC_EN_PROD_EVENT |
			  FX3_DMA_SYNC_EN_PROD_INT | FX3_DMA_SYNC_CONS(FX3_DMA_IP_UIB, idx) |
			  FX3_DMA_SYNC_EN_CONS_EVENT | FX3_DMA_SYNC_EN_CONS_INT;
		d->size =
			FIELD_PREP(FX3_DMA_SIZE_BYTE_COUNT, len) | bufsize | FX3_DMA_SIZE_OCCUPIED;
	} else {
		d->sync = FX3_DMA_SYNC_PROD(FX3_DMA_IP_UIBIN, idx) | FX3_DMA_SYNC_EN_PROD_EVENT |
			  FX3_DMA_SYNC_EN_PROD_INT | FX3_DMA_SYNC_CONS(FX3_DMA_IP_CPU, 0U) |
			  FX3_DMA_SYNC_EN_CONS_EVENT | FX3_DMA_SYNC_EN_CONS_INT;
		d->size = bufsize;
	}
	d->chain = FX3_DMA_CHAIN(FX3_DMA_DSCR_NONE, FX3_DMA_DSCR_NONE);
	fx3_dma_sync_for_device();

	sys_write32(sys_read32(sck + FX3_SCK_STATUS) | FX3_SCK_STATUS_GO_ENABLE,
		    sck + FX3_SCK_STATUS);
	return 0;
}

/*
 * Start a data endpoint's socket on an empty ring: descriptors not handed
 * over are empty for IN (the socket, the consumer, waits for a produce
 * event) and occupied for OUT (the socket, the producer, waits for a
 * consume event), as in the SoC's DMA driver.
 */
static void udc_fx3_ring_start(const struct device *dev, uint8_t ep)
{
	struct udc_fx3_ring *r = ep_ring(dev, ep);
	uintptr_t sck = sck_base(dev, ep);
	uint8_t idx = USB_EP_GET_IDX(ep);
	bool in = USB_EP_DIR_IS_IN(ep);

	udc_fx3_sck_reset(dev, ep);
	for (unsigned int i = 0; i < RING; i++) {
		struct fx3_dma_dscr *d = fx3_dma_dscr_get(r->dscr[i]);
		uint16_t next = r->dscr[(i + 1U) % RING];

		d->buffer = 0U;
		if (in) {
			d->sync = FX3_DMA_SYNC_PROD(FX3_DMA_IP_CPU, 0U) |
				  FX3_DMA_SYNC_CONS(FX3_DMA_IP_UIB, idx) |
				  FX3_DMA_SYNC_EN_CONS_INT | FX3_DMA_SYNC_EN_CONS_EVENT;
			d->size = 0U;
		} else {
			d->sync = FX3_DMA_SYNC_PROD(FX3_DMA_IP_UIBIN, idx) |
				  FX3_DMA_SYNC_CONS(FX3_DMA_IP_CPU, 0U) | FX3_DMA_SYNC_EN_PROD_INT |
				  FX3_DMA_SYNC_EN_PROD_EVENT;
			d->size = FX3_DMA_SIZE_OCCUPIED;
		}
		d->chain = FX3_DMA_CHAIN(next, next);
		r->buf[i] = NULL;
	}
	r->head = 0U;
	r->tail = 0U;
	r->count = 0U;
	fx3_dma_sync_for_device();

	sys_write32(r->dscr[0], sck + FX3_SCK_DSCR);
	sys_write32(0U, sck + FX3_SCK_SIZE); /* no transfer limit */
	sys_write32(0U, sck + FX3_SCK_COUNT);
	sys_write32(FX3_SCK_INTR_ALL, sck + FX3_SCK_INTR);
	sys_write32(FX3_SCK_INTR_ERROR |
			    (in ? FX3_SCK_INTR_CONSUME_EVENT : FX3_SCK_INTR_PRODUCE_EVENT),
		    sck + FX3_SCK_INTR_MASK);
	sys_write32((FX3_SCK_STATUS_DEFAULT & ~FX3_SCK_STATUS_SUSP_TRANS) |
			    FX3_SCK_STATUS_GO_ENABLE,
		    sck + FX3_SCK_STATUS);
}

/* Stop a data endpoint's socket and give its requests back, in order. */
static void udc_fx3_ring_cancel(const struct device *dev, uint8_t ep, int err)
{
	struct udc_fx3_ring *r = ep_ring(dev, ep);

	udc_fx3_sck_reset(dev, ep);
	while (r->count > 0U) {
		struct net_buf *buf = r->buf[r->tail];

		r->buf[r->tail] = NULL;
		r->tail = (r->tail + 1U) % RING;
		r->count--;
		if (buf != NULL) {
			udc_submit_ep_event(dev, buf, err);
		}
	}
	udc_ep_set_busy(udc_get_ep_cfg(dev, ep), false);
}

/* Fill the next slot and hand it to the running socket. */
static void udc_fx3_ring_put(const struct device *dev, uint8_t ep, struct net_buf *buf,
			     uint8_t *data, size_t len)
{
	struct udc_fx3_ring *r = ep_ring(dev, ep);
	uint16_t n = r->dscr[r->head];
	struct fx3_dma_dscr *d = fx3_dma_dscr_get(n);
	uint32_t units = MAX(DIV_ROUND_UP(len, 16U), 1U);
	bool in = USB_EP_DIR_IS_IN(ep);

	d->buffer = (uint32_t)(uintptr_t)data;
	if (in) {
		d->size = FIELD_PREP(FX3_DMA_SIZE_BYTE_COUNT, len) |
			  FIELD_PREP(FX3_DMA_SIZE_BUFFER_SIZE, units) | FX3_DMA_SIZE_OCCUPIED;
	} else {
		d->size = FIELD_PREP(FX3_DMA_SIZE_BUFFER_SIZE, units);
	}
	r->buf[r->head] = buf;
	r->head = (r->head + 1U) % RING;
	r->count++;
	/* IN: the buffer is full (produce); OUT: it is free (consume). */
	fx3_dma_sck_event(sck_base(dev, ep), n, in);
}

/* Hand queued requests to a data endpoint's ring while there is room. */
static void udc_fx3_ring_fill(const struct device *dev, uint8_t ep)
{
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, ep);
	struct udc_fx3_ring *r = ep_ring(dev, ep);
	bool in = USB_EP_DIR_IS_IN(ep);
	struct net_buf *buf;

	if ((cfg == NULL) || !cfg->stat.enabled || cfg->stat.halted) {
		return;
	}

	while ((r->count < RING) && ((buf = udc_buf_peek(cfg)) != NULL)) {
		/* An IN request ending in a ZLP takes a second slot for it. */
		bool zlp = in && udc_ep_buf_has_zlp(buf) && (buf->len != 0U);
		size_t size = in ? buf->len : ROUND_UP(MAX(buf->size, 1U), 16U);

		if (zlp && ((r->count + 2U) > RING)) {
			break;
		}
		buf = udc_buf_get(cfg);
		if ((size > FX3_DMA_BUFFER_MAX) || ((uintptr_t)buf->data % 16U != 0U)) {
			udc_submit_ep_event(dev, buf, -EINVAL);
			continue;
		}
		if (in) {
			(void)sys_cache_data_flush_range(buf->data, buf->len);
			if (zlp) {
				udc_ep_buf_clear_zlp(buf);
				udc_fx3_ring_put(dev, ep, NULL, buf->data, buf->len);
				udc_fx3_ring_put(dev, ep, buf, buf->data, 0U);
			} else {
				udc_fx3_ring_put(dev, ep, buf, buf->data, buf->len);
			}
		} else {
			(void)sys_cache_data_invd_range(buf->data, size);
			udc_fx3_ring_put(dev, ep, buf, buf->data, size);
		}
	}
	udc_ep_set_busy(cfg, r->count > 0U);
}

/* Complete, in order, the slots the socket has finished with. */
static void udc_fx3_ring_retire(const struct device *dev, uint8_t ep)
{
	struct udc_fx3_ring *r = ep_ring(dev, ep);
	bool in = USB_EP_DIR_IS_IN(ep);

	while (r->count > 0U) {
		uint32_t size = fx3_dma_dscr_size(r->dscr[r->tail]);
		struct net_buf *buf = r->buf[r->tail];

		/* Written back empty after IN, occupied after OUT. */
		if (((size & FX3_DMA_SIZE_OCCUPIED) != 0U) == in) {
			break;
		}
		r->buf[r->tail] = NULL;
		r->tail = (r->tail + 1U) % RING;
		r->count--;
		if (buf == NULL) {
			continue;
		}
		if (!in) {
			size_t len = MIN(FIELD_GET(FX3_DMA_SIZE_BYTE_COUNT, size),
					 net_buf_tailroom(buf));

			/* Lines the CPU may have read meanwhile hold stale data. */
			(void)sys_cache_data_invd_range(buf->data, buf->size);
			net_buf_add(buf, len);
		}
		udc_submit_ep_event(dev, buf, 0);
	}
	udc_ep_set_busy(udc_get_ep_cfg(dev, ep), r->count > 0U);
}

/* Let the controller go on with the data or status stage. */
static void udc_fx3_ep0_ack(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	if (!priv->setup_acked) {
		priv->setup_acked = true;
		uib_set(dev, DEV_CS, DEV_CS_SETUP_CLR_BUSY);
	}
}

static void udc_fx3_ep0_enable_hw(const struct device *dev)
{
	uib_set(dev, IEPM_CS, IEPM_EPM_FLUSH | IEPM_EPM_MUX_RESET);
	k_busy_wait(1);
	uib_clr(dev, IEPM_CS, IEPM_EPM_FLUSH | IEPM_EPM_MUX_RESET);
	k_busy_wait(1);
	uib_wr(dev, EEPM_ENDPOINT(0), EP0_MPS);
	uib_wr(dev, IEPM_ENDPOINT(0), EP0_MPS);
	uib_wr(dev, DEV_EPI_CS(0),
	       (uib_rd(dev, DEV_EPI_CS(0)) & ~(EP_PAYLOAD | EP_STALL)) | EP_VALID | EP0_MPS);
	uib_wr(dev, DEV_EPO_CS(0),
	       (uib_rd(dev, DEV_EPO_CS(0)) & ~(EP_PAYLOAD | EP_STALL)) | EP_VALID | EP0_MPS);
}

/* Status IN stage: releasing the controller completes it. */
static void udc_fx3_ep0_status_in(const struct device *dev, struct udc_ep_config *cfg)
{
	struct udc_fx3_data *priv = udc_get_private(dev);
	struct net_buf *buf;

	if (priv->fake_status) {
		/* The SET_ADDRESS the controller did itself: nothing to do. */
		priv->fake_status = false;
		if (priv->setup_deferred) {
			priv->setup_deferred = false;
			k_event_post(&priv->events, EVT_SETUP);
		}
	} else {
		udc_fx3_ep0_ack(dev);
	}
	buf = udc_buf_get(cfg);
	udc_submit_ep_event(dev, buf, 0);
}

/* Start EP0's next queued request, if it is idle. */
static void udc_fx3_xfer_start(const struct device *dev, uint8_t ep)
{
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, ep);
	struct net_buf *buf;
	struct udc_buf_info *bi;
	int err;

	if ((cfg == NULL) || udc_ep_is_busy(cfg) || cfg->stat.halted) {
		return;
	}
	buf = udc_buf_peek(cfg);
	if (buf == NULL) {
		return;
	}
	bi = udc_get_buf_info(buf);

	if (ep == USB_CONTROL_EP_OUT) {
		if (bi->setup) {
			return; /* waits for the next SETUP packet */
		}
		udc_fx3_ep0_ack(dev);
	} else if (ep == USB_CONTROL_EP_IN) {
		if (bi->status) {
			udc_fx3_ep0_status_in(dev, cfg);
			return;
		}
		udc_fx3_ep0_ack(dev);
	}

	if (USB_EP_DIR_IS_IN(ep)) {
		err = udc_fx3_sck_start(dev, ep, buf->data, buf->len, buf->len);
	} else {
		err = udc_fx3_sck_start(dev, ep, buf->data, buf->size, 0U);
	}
	if (err != 0) {
		buf = udc_buf_get(cfg);
		udc_submit_ep_event(dev, buf, err);
		return;
	}
	udc_ep_set_busy(cfg, true);
}

/* EP0 only: the data endpoints use their rings. */
static void udc_fx3_done(const struct device *dev, uint8_t ep, int err)
{
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, ep);
	struct net_buf *buf;

	if (!udc_ep_is_busy(cfg)) {
		return; /* cancelled by a new SETUP or a reset */
	}

	buf = udc_buf_peek(cfg);
	if (buf == NULL) {
		udc_ep_set_busy(cfg, false);
		return;
	}

	if ((err == 0) && USB_EP_DIR_IS_IN(ep) && udc_ep_buf_has_zlp(buf)) {
		udc_ep_buf_clear_zlp(buf);
		err = udc_fx3_sck_start(dev, ep, buf->data, 0U, 0U);
		if (err == 0) {
			return;
		}
	}

	buf = udc_buf_get(cfg);
	udc_ep_set_busy(cfg, false);
	if ((err == 0) && USB_EP_DIR_IS_OUT(ep)) {
		uint32_t size = fx3_dma_dscr_size(ep0_dscr(dev, ep));
		size_t len = MIN(FIELD_GET(FX3_DMA_SIZE_BYTE_COUNT, size), net_buf_tailroom(buf));

		(void)sys_cache_data_invd_range(buf->data, buf->size);
		net_buf_add(buf, len);
	}
	udc_submit_ep_event(dev, buf, err);
}

static void udc_fx3_handle_setup(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);
	uint8_t addr = FIELD_GET(DEV_CS_ADDR, uib_rd(dev, DEV_CS));
	struct usb_setup_packet setup;
	unsigned int key;

	if ((addr != priv->addr) && (addr != 0U)) {
		/* The controller did a SET_ADDRESS: tell the stack first. */
		struct usb_setup_packet set_addr = {
			.bmRequestType = 0x00,
			.bRequest = USB_SREQ_SET_ADDRESS,
			.wValue = sys_cpu_to_le16(addr),
		};

		priv->addr = addr;
		priv->fake_status = true;
		priv->setup_deferred = true;
		LOG_DBG("address %u", addr);
		udc_setup_received(dev, &set_addr);
		return;
	}
	if (priv->setup_deferred) {
		return; /* still waiting for that status stage */
	}

	key = irq_lock();
	memcpy(&setup, priv->setup, sizeof(setup));
	irq_unlock(key);

	udc_fx3_sck_reset(dev, USB_CONTROL_EP_IN);
	udc_fx3_sck_reset(dev, USB_CONTROL_EP_OUT);
	if (USB_REQTYPE_GET_DIR(setup.bmRequestType) == USB_REQTYPE_DIR_TO_HOST) {
		uib_wr(dev, DEV_EPI_XFER_CNT(0), sys_le16_to_cpu(setup.wLength));
	} else {
		uib_wr(dev, DEV_EPO_XFER_CNT(0), sys_le16_to_cpu(setup.wLength));
	}
	priv->setup_acked = false;

	LOG_DBG("setup %02x %02x %04x %04x %04x", setup.bmRequestType, setup.bRequest,
		sys_le16_to_cpu(setup.wValue), sys_le16_to_cpu(setup.wIndex),
		sys_le16_to_cpu(setup.wLength));
	udc_setup_received(dev, &setup);
}

static void udc_fx3_handle_reset(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	/*
	 * A bus reset also ends a suspend, and the controller reports no
	 * resume then; the stack's reset handling clears its own state.
	 */
	if (udc_is_suspended(dev)) {
		udc_set_suspended(dev, false);
	}

	udc_fx3_sck_reset(dev, USB_CONTROL_EP_IN);
	udc_fx3_sck_reset(dev, USB_CONTROL_EP_OUT);
	udc_fx3_ep0_enable_hw(dev);
	priv->addr = 0U;
	priv->speed_hs = false;
	priv->fake_status = false;
	priv->setup_deferred = false;
	udc_ep_set_busy(udc_get_ep_cfg(dev, USB_CONTROL_EP_IN), false);
	udc_ep_set_busy(udc_get_ep_cfg(dev, USB_CONTROL_EP_OUT), false);

	/*
	 * The stack picks its descriptors by the speed it reads at the reset
	 * event, and HSGRANT comes after URESET: report the reset at HSGRANT,
	 * or at the first SETUP packet when the host stays at full speed.
	 */
	priv->reset_pending = true;
}

static void udc_fx3_report_reset(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	if (priv->reset_pending) {
		priv->reset_pending = false;
		udc_submit_event(dev, UDC_EVT_RESET, 0);
	}
}

static void udc_fx3_thread(void *arg1, void *arg2, void *arg3)
{
	const struct device *dev = arg1;
	struct udc_fx3_data *priv = udc_get_private(dev);

	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);

	while (true) {
		uint32_t evt = k_event_wait_safe(&priv->events, EVT_ALL, false, K_FOREVER);

		udc_lock_internal(dev, K_FOREVER);
		if ((evt & EVT_VBUS) != 0U) {
			bool vbus = (sys_read32(GCTL_IOPOWER) & GCTL_IOPOWER_VBUS) != 0U;

			if (vbus != priv->vbus) {
				priv->vbus = vbus;
				udc_submit_event(
					dev, vbus ? UDC_EVT_VBUS_READY : UDC_EVT_VBUS_REMOVED, 0);
			}
		}
		/*
		 * Suspend first: when both come in one go, the bus went idle
		 * (before the host's first reset, or between its retries) and
		 * then the reset ended the suspend.
		 */
		if (((evt & EVT_SUSPEND) != 0U) && !udc_is_suspended(dev)) {
			udc_set_suspended(dev, true);
			udc_submit_event(dev, UDC_EVT_SUSPEND, 0);
		}
		if (((evt & EVT_RESUME) != 0U) && udc_is_suspended(dev)) {
			udc_set_suspended(dev, false);
			udc_submit_event(dev, UDC_EVT_RESUME, 0);
		}
		if ((evt & EVT_RESET) != 0U) {
			udc_fx3_handle_reset(dev);
		}
		if ((evt & EVT_HSGRANT) != 0U) {
			priv->speed_hs = (uib_rd(dev, DEV_PWR_CS) & DEV_PWR_HSM) != 0U;
			udc_fx3_report_reset(dev);
		}
		if ((evt & EVT_SETUP) != 0U) {
			udc_fx3_report_reset(dev);
			udc_fx3_handle_setup(dev);
		}
		if ((evt & EVT_EP) != 0U) {
			uint32_t err = (uint32_t)atomic_clear(&priv->ep_err);
			uint32_t done = (uint32_t)atomic_clear(&priv->ep_done) | err;
			uint32_t start = done | (uint32_t)atomic_clear(&priv->ep_queued);

			for (uint32_t m = done; m != 0U; m &= m - 1U) {
				unsigned int bit = find_lsb_set(m) - 1U;
				uint8_t ep = bit_ep(bit);
				bool failed = (err & BIT(bit)) != 0U;

				if (USB_EP_GET_IDX(ep) == 0U) {
					udc_fx3_done(dev, ep, failed ? -EIO : 0);
				} else if (failed) {
					udc_fx3_ring_retire(dev, ep);
					udc_fx3_ring_cancel(dev, ep, -EIO);
					udc_fx3_ring_start(dev, ep);
				} else {
					udc_fx3_ring_retire(dev, ep);
				}
			}
			for (uint32_t m = start; m != 0U; m &= m - 1U) {
				uint8_t ep = bit_ep(find_lsb_set(m) - 1U);

				if (USB_EP_GET_IDX(ep) == 0U) {
					udc_fx3_xfer_start(dev, ep);
				} else {
					udc_fx3_ring_fill(dev, ep);
				}
			}
		}
		if ((evt & EVT_SETUP) != 0U) {
			udc_fx3_xfer_start(dev, USB_CONTROL_EP_IN);
			udc_fx3_xfer_start(dev, USB_CONTROL_EP_OUT);
		}
		udc_unlock_internal(dev);
	}
}

static void udc_fx3_core_isr(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);
	uint32_t ctl = uib_rd(dev, DEV_CTL_INTR) & uib_rd(dev, DEV_CTL_INTR_MASK);
	uint32_t evt = 0U;

	uib_wr(dev, DEV_CTL_INTR, ctl);

	/* Every (micro)frame, so straight from here like udc_dwc2. */
	if (IS_ENABLED(CONFIG_UDC_ENABLE_SOF) && ((ctl & CTL_SOF) != 0U)) {
		udc_submit_sof_event(dev);
	}

	if ((ctl & CTL_SUDAV) != 0U) {
		/* A new SETUP clears the protocol stall of the last one. */
		uib_clr(dev, DEV_EPI_CS(0), EP_STALL);
		uib_clr(dev, DEV_EPO_CS(0), EP_STALL);
		priv->setup[0] = uib_rd(dev, DEV_SETUPDAT0);
		priv->setup[1] = uib_rd(dev, DEV_SETUPDAT1);
		evt |= EVT_SETUP;
	}
	evt |= ((ctl & CTL_URESET) != 0U) ? EVT_RESET : 0U;
	evt |= ((ctl & CTL_HSGRANT) != 0U) ? EVT_HSGRANT : 0U;
	evt |= ((ctl & CTL_SUSP) != 0U) ? EVT_SUSPEND : 0U;
	evt |= ((ctl & CTL_URESUME) != 0U) ? EVT_RESUME : 0U;

	if (evt != 0U) {
		k_event_post(&priv->events, evt);
	}
}

static void udc_fx3_power_isr(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	if ((sys_read32(GCTL_IOPOWER_INTR) & GCTL_IOPOWER_VBUS) != 0U) {
		sys_write32(GCTL_IOPOWER_VBUS, GCTL_IOPOWER_INTR);
		k_event_post(&priv->events, EVT_VBUS);
	}
}

/* Socket interrupts of one adapter: bit n of its global SCK_INTR is socket n. */
static uint32_t udc_fx3_dma_adapter(uintptr_t base, uint32_t done_evt, uint32_t *err,
				    unsigned int shift)
{
	uint32_t pending = sys_read32(base + SCK_GLOBAL_INTR) & GENMASK(NUM_EPS_MAX - 1U, 0);
	uint32_t done = 0U;

	for (uint32_t m = pending; m != 0U; m &= m - 1U) {
		unsigned int n = find_lsb_set(m) - 1U;
		uintptr_t sck = base + SCK_BASE + FX3_SCK_STRIDE * n;
		uint32_t intr =
			sys_read32(sck + FX3_SCK_INTR) & sys_read32(sck + FX3_SCK_INTR_MASK);

		sys_write32(intr, sck + FX3_SCK_INTR);
		if ((intr & FX3_SCK_INTR_ERROR) != 0U) {
			*err |= BIT(shift + n);
		} else if ((intr & done_evt) != 0U) {
			done |= BIT(shift + n);
		}
	}

	return done;
}

static void udc_fx3_dma_isr(const struct device *dev)
{
	const struct udc_fx3_config *config = dev->config;
	struct udc_fx3_data *priv = udc_get_private(dev);
	uint32_t err = 0U;
	uint32_t done;

	done = udc_fx3_dma_adapter(config->uib, FX3_SCK_INTR_CONSUME_EVENT, &err, 16U);
	done |= udc_fx3_dma_adapter(config->uibin, FX3_SCK_INTR_PRODUCE_EVENT, &err, 0U);

	if ((done | err) != 0U) {
		atomic_or(&priv->ep_done, (atomic_val_t)done);
		atomic_or(&priv->ep_err, (atomic_val_t)err);
		k_event_post(&priv->events, EVT_EP);
	}
}

static int udc_fx3_ep_enqueue(const struct device *dev, struct udc_ep_config *const cfg,
			      struct net_buf *buf)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	udc_buf_put(cfg, buf);
	atomic_or(&priv->ep_queued, (atomic_val_t)ep_bit(cfg->addr));
	k_event_post(&priv->events, EVT_EP);

	return 0;
}

static int udc_fx3_ep_dequeue(const struct device *dev, struct udc_ep_config *const cfg)
{
	unsigned int key;

	if (USB_EP_GET_IDX(cfg->addr) != 0U) {
		udc_fx3_ring_cancel(dev, cfg->addr, -ECONNABORTED);
		udc_ep_cancel_queued(dev, cfg);
		udc_fx3_ring_start(dev, cfg->addr);
		return 0;
	}

	key = irq_lock();
	udc_fx3_sck_reset(dev, cfg->addr);
	udc_ep_cancel_queued(dev, cfg);
	udc_ep_set_busy(cfg, false);
	irq_unlock(key);

	return 0;
}

/* Reset an endpoint's data toggle to DATA0 (TRM 10.11.5). */
static void udc_fx3_toggle_reset(const struct device *dev, uint8_t ep)
{
	uint32_t sel =
		FIELD_PREP(TOGGLE_EP, USB_EP_GET_IDX(ep)) | (USB_EP_DIR_IS_IN(ep) ? TOGGLE_IO : 0U);
	uint32_t val = sel;

	for (int i = 0; i < 2; i++, val |= TOGGLE_R) {
		/* Writing TOGGLE_VALID as 0 clears it and starts the step. */
		uib_wr(dev, DEV_TOGGLE, val);
		for (int t = 0; (uib_rd(dev, DEV_TOGGLE) & TOGGLE_VALID) == 0U; t++) {
			if (t == 100) {
				LOG_ERR("ep 0x%02x toggle reset timeout", ep);
				return;
			}
			k_busy_wait(1);
		}
	}
}

static int udc_fx3_ep_enable(const struct device *dev, struct udc_ep_config *const cfg)
{
	uint8_t idx = USB_EP_GET_IDX(cfg->addr);
	uint16_t mps = udc_mps_ep_size(cfg);
	uint32_t extra = USB_MPS_ADDITIONAL_TRANSACTIONS(cfg->mps);
	uint32_t isoinpks = 0U;
	uint32_t type;

	if (idx == 0U) {
		return 0;
	}

	switch (cfg->attributes & USB_EP_TRANSFER_TYPE_MASK) {
	case USB_EP_TYPE_ISO:
		type = 1U;
		isoinpks = 1U + extra;
		if ((extra != 0U) && (idx != 3U) && (idx != 7U)) {
			return -ENOTSUP;
		}
		break;
	case USB_EP_TYPE_BULK:
		type = 2U;
		break;
	case USB_EP_TYPE_INTERRUPT:
		type = 3U;
		if (extra != 0U) {
			return -ENOTSUP;
		}
		break;
	default:
		return -ENOTSUP;
	}

	udc_fx3_sck_reset(dev, cfg->addr);
	if (USB_EP_DIR_IS_IN(cfg->addr)) {
		uib_wr(dev, EEPM_ENDPOINT(idx), mps);
	} else {
		uib_wr(dev, IEPM_ENDPOINT(idx), mps);
	}
	/* PAYLOAD 0 means 1024; writing 0 to the status bits leaves them. */
	uib_wr(dev, ep_cs(cfg->addr),
	       FIELD_PREP(EP_TYPE, type) | FIELD_PREP(EP_ISOINPKS, isoinpks) |
		       FIELD_PREP(EP_PAYLOAD, mps & EP_PAYLOAD) | EP_VALID);
	udc_fx3_toggle_reset(dev, cfg->addr);
	udc_fx3_ring_start(dev, cfg->addr);

	LOG_DBG("Enable ep 0x%02x type %u mps %u", cfg->addr, type, mps);
	return 0;
}

static int udc_fx3_ep_disable(const struct device *dev, struct udc_ep_config *const cfg)
{
	if (USB_EP_GET_IDX(cfg->addr) != 0U) {
		uib_wr(dev, ep_cs(cfg->addr), uib_rd(dev, ep_cs(cfg->addr)) & ~EP_VALID);
		udc_fx3_ring_cancel(dev, cfg->addr, -ECONNABORTED);
	}

	LOG_DBG("Disable ep 0x%02x", cfg->addr);
	return 0;
}

static int udc_fx3_ep_set_halt(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	if (USB_EP_GET_IDX(cfg->addr) != 0U) {
		uib_set(dev, ep_cs(cfg->addr), EP_STALL);
		cfg->stat.halted = true;
		LOG_DBG("Halt ep 0x%02x", cfg->addr);
		return 0;
	}

	/*
	 * Protocol stall: both directions stall until the next SETUP, which
	 * the interrupt clears (as the SDK does).
	 */
	uib_set(dev, DEV_EPI_CS(0), EP_STALL);
	uib_set(dev, DEV_EPO_CS(0), EP_STALL);
	priv->setup_acked = true;
	uib_set(dev, DEV_CS, DEV_CS_SETUP_CLR_BUSY);
	LOG_DBG("Stall ep 0x%02x", cfg->addr);

	return 0;
}

static int udc_fx3_ep_clear_halt(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	if (USB_EP_GET_IDX(cfg->addr) != 0U) {
		uib_clr(dev, ep_cs(cfg->addr), EP_STALL);
		udc_fx3_toggle_reset(dev, cfg->addr);
	}
	cfg->stat.halted = false;

	/* Start what was queued while the endpoint was halted. */
	atomic_or(&priv->ep_queued, (atomic_val_t)ep_bit(cfg->addr));
	k_event_post(&priv->events, EVT_EP);

	LOG_DBG("Clear halt ep 0x%02x", cfg->addr);
	return 0;
}

static int udc_fx3_set_address(const struct device *dev, const uint8_t addr)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	/* The controller has already taken the address (see the top). */
	if (addr != priv->addr) {
		LOG_DBG("address %u, controller has %u", addr, priv->addr);
	}

	return 0;
}

static int udc_fx3_host_wakeup(const struct device *dev)
{
	return -ENOTSUP;
}

static enum udc_bus_speed udc_fx3_device_speed(const struct device *dev)
{
	struct udc_fx3_data *priv = udc_get_private(dev);

	return priv->speed_hs ? UDC_BUS_SPEED_HS : UDC_BUS_SPEED_FS;
}

static int udc_fx3_enable(const struct device *dev)
{
	unsigned int key;

	/* USB 2.0 PHY enable (SDK CyFx3BootUsbPhyEnable, USB 2.0 branch). */
	uib_wr(dev, EHCI_PORTSC, PORTSC_WKOC_E);
	uib_clr(dev, DEV_EPI_CS(0), EP_VALID);
	uib_clr(dev, DEV_EPO_CS(0), EP_VALID);
	k_busy_wait(2);
	uib_wr(dev, OTG_CTRL, OTG_DEV_ENABLE);
	k_busy_wait(100);
	uib_wr(dev, PHY_CLK_AND_TEST, PHY_DATABUS16_8 | PHY_VLOAD | PHY_SUSPEND_N | PHY_EN_SWITCH);
	k_busy_wait(80);

	/* The endpoint memory clock moves to the PHY clock, then connect. */
	key = irq_lock();
	uib_clock_set(UIB_CLK_SRC_BUS, UIB_CLK_SRC_USB2_PHY);
	udc_fx3_ep0_enable_hw(dev);
	uib_wr(dev, DEV_CTL_INTR, UINT32_MAX);
	uib_wr(dev, DEV_CTL_INTR_MASK, DEV_CTL_EVENTS);
	uib_wr(dev, UIB_INTR_MASK, UIB_INTR_DEV_CTL);
	uib_clr(dev, DEV_PWR_CS, DEV_PWR_DISCON);
	irq_unlock(key);

	LOG_DBG("Enable device %p", dev);
	return 0;
}

static int udc_fx3_disable(const struct device *dev)
{
	unsigned int key = irq_lock();

	uib_set(dev, DEV_PWR_CS, DEV_PWR_DISCON);
	uib_wr(dev, UIB_INTR_MASK, 0U);
	uib_wr(dev, DEV_CTL_INTR_MASK, 0U);
	uib_wr(dev, OTG_CTRL, 0U);
	uib_clock_set(UIB_CLK_SRC_BUS, UIB_CLK_SRC_BUS);
	irq_unlock(key);

	LOG_DBG("Disable device %p", dev);
	return 0;
}

/*
 * Disconnect and hold the UIB block in reset, its interrupts masked. An
 * image started without a reset (from a debugger) finds the controller as
 * the last one left it: connected, with interrupts unmasked (start of
 * frame every 125 us) and sockets running.
 */
static void udc_fx3_quiesce(const struct device *dev)
{
	unsigned int key = irq_lock();

	uib_set(dev, DEV_PWR_CS, DEV_PWR_DISCON);
	uib_wr(dev, UIB_INTR_MASK, 0U);
	uib_wr(dev, DEV_CTL_INTR_MASK, 0U);
	uib_wr(dev, DEV_EP_INTR_MASK, 0U);
	sys_write32(sys_read32(GCTL_IOPOWER_INTR_MASK) & ~GCTL_IOPOWER_VBUS,
		    GCTL_IOPOWER_INTR_MASK);
	irq_unlock(key);
	uib_wr(dev, OTG_CTRL, 0U);
	uib_wr(dev, UIB_POWER, 0U);
}

static int udc_fx3_init(const struct device *dev)
{
	const struct udc_fx3_config *config = dev->config;
	struct udc_fx3_data *priv = udc_get_private(dev);
	unsigned int key;
	int t;

	/* Disconnected, the UIB block in reset. */
	udc_fx3_quiesce(dev);
	k_busy_wait(10);

	/* D+/D- to the PHY, the UIB clocks from the bus clock, PHY power. */
	gctl_control_update(GCTL_CONTROL_ANALOG_SWITCH, 0U);
	uib_clock_set(UIB_CLK_SRC_BUS, UIB_CLK_SRC_BUS);
	gctl_control_update(0U, GCTL_CONTROL_USB_POWER_EN);
	k_busy_wait(100);

	/* UIB out of reset (TRM 10.9.4). */
	uib_wr(dev, UIB_POWER, UIB_POWER_RESETN);
	for (t = 0; (uib_rd(dev, UIB_POWER) & UIB_POWER_ACTIVE) == 0U; t++) {
		if (t == 1000) {
			LOG_ERR("UIB not active");
			return -EIO;
		}
		k_busy_wait(10);
	}

	uib_wr(dev, PHY_CLK_AND_TEST, PHY_DATABUS16_8 | PHY_VLOAD | PHY_SUSPEND_N | PHY_EN_SWITCH);
	uib_wr(dev, UIB_INTR_MASK, 0U);
	uib_wr(dev, DEV_CTL_INTR_MASK, 0U);
	uib_wr(dev, DEV_EP_INTR_MASK, 0U);
	uib_wr(dev, DEV_CTL_INTR, UINT32_MAX);
	uib_wr(dev, DEV_EP_INTR, UINT32_MAX);
	for (uint32_t ep = 1; ep < NUM_EPS_MAX; ep++) {
		uib_clr(dev, DEV_EPI_CS(ep), EP_VALID);
		uib_clr(dev, DEV_EPO_CS(ep), EP_VALID);
	}

	if (udc_ep_enable_internal(dev, USB_CONTROL_EP_OUT, USB_EP_TYPE_CONTROL, EP0_MPS, 0)) {
		LOG_ERR("Failed to enable control endpoint");
		return -EIO;
	}
	if (udc_ep_enable_internal(dev, USB_CONTROL_EP_IN, USB_EP_TYPE_CONTROL, EP0_MPS, 0)) {
		LOG_ERR("Failed to enable control endpoint");
		return -EIO;
	}

	/* The stack's event callback is set now: interrupts may come in. */
	for (size_t i = 0; i < ARRAY_SIZE(config->irq); i++) {
		irq_enable(config->irq[i]);
	}

	/* VBUS changes from now on, and the present state once. */
	priv->vbus = false;
	key = irq_lock();
	sys_write32(GCTL_IOPOWER_VBUS, GCTL_IOPOWER_INTR);
	sys_write32(sys_read32(GCTL_IOPOWER_INTR_MASK) | GCTL_IOPOWER_VBUS, GCTL_IOPOWER_INTR_MASK);
	irq_unlock(key);
	k_event_post(&priv->events, EVT_VBUS);

	return 0;
}

static int udc_fx3_shutdown(const struct device *dev)
{
	const struct udc_fx3_config *config = dev->config;
	unsigned int key;

	if (udc_ep_disable_internal(dev, USB_CONTROL_EP_OUT)) {
		LOG_ERR("Failed to disable control endpoint");
		return -EIO;
	}
	if (udc_ep_disable_internal(dev, USB_CONTROL_EP_IN)) {
		LOG_ERR("Failed to disable control endpoint");
		return -EIO;
	}

	key = irq_lock();
	sys_write32(sys_read32(GCTL_IOPOWER_INTR_MASK) & ~GCTL_IOPOWER_VBUS,
		    GCTL_IOPOWER_INTR_MASK);
	for (size_t i = 0; i < ARRAY_SIZE(config->irq); i++) {
		irq_disable(config->irq[i]);
	}
	irq_unlock(key);

	uib_wr(dev, UIB_POWER, 0U);
	gctl_control_update(GCTL_CONTROL_USB_POWER_EN, 0U);

	return 0;
}

static int udc_fx3_driver_preinit(const struct device *dev)
{
	const struct udc_fx3_config *config = dev->config;
	struct udc_fx3_data *priv = udc_get_private(dev);
	struct udc_data *data = dev->data;
	int err;

	k_mutex_init(&data->mutex);
	k_event_init(&priv->events);

	data->caps.hs = config->hs;
	data->caps.mps0 = UDC_MPS0_64;
	data->caps.out_ack = true;
	data->caps.can_detect_vbus = true;

	for (size_t i = 0; i < config->num_of_eps; i++) {
		struct udc_ep_config *out = &config->ep_cfg_out[i];
		struct udc_ep_config *in = &config->ep_cfg_in[i];

		out->caps.out = 1;
		in->caps.in = 1;
		if (i == 0) {
			out->caps.control = 1;
			out->caps.mps = EP0_MPS;
			in->caps.control = 1;
			in->caps.mps = EP0_MPS;
		} else {
			out->caps.bulk = 1;
			out->caps.interrupt = 1;
			out->caps.iso = 1;
			out->caps.mps = config->hs ? 1024U : 64U;
			in->caps.bulk = 1;
			in->caps.interrupt = 1;
			in->caps.iso = 1;
			in->caps.mps = config->hs ? 1024U : 64U;
			/* Up to 3 packets per microframe on EP3 and EP7 only. */
			out->caps.high_bandwidth = config->hs && ((i == 3) || (i == 7));
			in->caps.high_bandwidth = config->hs && ((i == 3) || (i == 7));
		}
		out->addr = USB_EP_DIR_OUT | i;
		in->addr = USB_EP_DIR_IN | i;

		err = udc_register_ep(dev, out);
		if (err == 0) {
			err = udc_register_ep(dev, in);
		}
		if (err != 0) {
			LOG_ERR("Failed to register endpoint");
			return err;
		}
	}

	err = fx3_dma_dscr_alloc(&priv->ep0_dscr[0]);
	if (err == 0) {
		err = fx3_dma_dscr_alloc(&priv->ep0_dscr[1]);
	}
	for (size_t i = 1; (i < config->num_of_eps) && (err == 0); i++) {
		for (unsigned int j = 0; (j < RING) && (err == 0); j++) {
			err = fx3_dma_dscr_alloc(&priv->ring[0][i].dscr[j]);
			if (err == 0) {
				err = fx3_dma_dscr_alloc(&priv->ring[1][i].dscr[j]);
			}
		}
	}
	if (err != 0) {
		LOG_ERR("No DMA descriptors");
		return err;
	}

	udc_fx3_quiesce(dev);
	config->make_thread(dev);
	config->irq_config();

	return 0;
}

static void udc_fx3_lock(const struct device *dev)
{
	udc_lock_internal(dev, K_FOREVER);
}

static void udc_fx3_unlock(const struct device *dev)
{
	udc_unlock_internal(dev);
}

static const struct udc_api udc_fx3_api = {
	.lock = udc_fx3_lock,
	.unlock = udc_fx3_unlock,
	.device_speed = udc_fx3_device_speed,
	.init = udc_fx3_init,
	.enable = udc_fx3_enable,
	.disable = udc_fx3_disable,
	.shutdown = udc_fx3_shutdown,
	.set_address = udc_fx3_set_address,
	.host_wakeup = udc_fx3_host_wakeup,
	.ep_enable = udc_fx3_ep_enable,
	.ep_disable = udc_fx3_ep_disable,
	.ep_set_halt = udc_fx3_ep_set_halt,
	.ep_clear_halt = udc_fx3_ep_clear_halt,
	.ep_enqueue = udc_fx3_ep_enqueue,
	.ep_dequeue = udc_fx3_ep_dequeue,
};

#define UDC_FX3_DEVICE_DEFINE(n)                                                                   \
	BUILD_ASSERT(DT_INST_PROP(n, num_bidir_endpoints) <= NUM_EPS_MAX);                         \
                                                                                                   \
	K_KERNEL_STACK_DEFINE(udc_fx3_stack_##n, CONFIG_UDC_INFINEON_FX3_STACK_SIZE);              \
                                                                                                   \
	static void udc_fx3_irq_config_##n(void)                                                   \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQ_BY_IDX(n, 0, irq), DT_INST_IRQ_BY_IDX(n, 0, priority),     \
			    udc_fx3_dma_isr, DEVICE_DT_INST_GET(n), 0);                            \
		IRQ_CONNECT(DT_INST_IRQ_BY_IDX(n, 1, irq), DT_INST_IRQ_BY_IDX(n, 1, priority),     \
			    udc_fx3_core_isr, DEVICE_DT_INST_GET(n), 0);                           \
		IRQ_CONNECT(DT_INST_IRQ_BY_IDX(n, 2, irq), DT_INST_IRQ_BY_IDX(n, 2, priority),     \
			    udc_fx3_power_isr, DEVICE_DT_INST_GET(n), 0);                          \
	}                                                                                          \
                                                                                                   \
	static void udc_fx3_make_thread_##n(const struct device *dev)                              \
	{                                                                                          \
		struct udc_fx3_data *priv = udc_get_private(dev);                                  \
                                                                                                   \
		k_thread_create(&priv->thread_data, udc_fx3_stack_##n,                             \
				K_KERNEL_STACK_SIZEOF(udc_fx3_stack_##n), udc_fx3_thread,          \
				(void *)dev, NULL, NULL,                                           \
				K_PRIO_COOP(CONFIG_UDC_INFINEON_FX3_THREAD_PRIORITY), K_ESSENTIAL, \
				K_NO_WAIT);                                                        \
		k_thread_name_set(&priv->thread_data, dev->name);                                  \
	}                                                                                          \
                                                                                                   \
	static struct udc_ep_config ep_cfg_out_##n[DT_INST_PROP(n, num_bidir_endpoints)];          \
	static struct udc_ep_config ep_cfg_in_##n[DT_INST_PROP(n, num_bidir_endpoints)];           \
                                                                                                   \
	static const struct udc_fx3_config udc_fx3_config_##n = {                                  \
		.uib = DT_INST_REG_ADDR_BY_IDX(n, 0),                                              \
		.uibin = DT_INST_REG_ADDR_BY_IDX(n, 1),                                            \
		.num_of_eps = DT_INST_PROP(n, num_bidir_endpoints),                                \
		.ep_cfg_in = ep_cfg_in_##n,                                                        \
		.ep_cfg_out = ep_cfg_out_##n,                                                      \
		.irq_config = udc_fx3_irq_config_##n,                                              \
		.irq = {DT_INST_IRQ_BY_IDX(n, 0, irq), DT_INST_IRQ_BY_IDX(n, 1, irq),              \
			DT_INST_IRQ_BY_IDX(n, 2, irq)},                                            \
		.make_thread = udc_fx3_make_thread_##n,                                            \
		.hs = DT_INST_ENUM_IDX_OR(n, maximum_speed, 2) >= 2,                               \
	};                                                                                         \
                                                                                                   \
	static struct udc_fx3_data udc_priv_##n;                                                   \
                                                                                                   \
	static struct udc_data udc_data_##n = {                                                    \
		.mutex = Z_MUTEX_INITIALIZER(udc_data_##n.mutex),                                  \
		.priv = &udc_priv_##n,                                                             \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, udc_fx3_driver_preinit, NULL, &udc_data_##n, &udc_fx3_config_##n, \
			      POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &udc_fx3_api);

DT_INST_FOREACH_STATUS_OKAY(UDC_FX3_DEVICE_DEFINE)
