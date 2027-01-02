/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon EZ-USB FX20 USB device controller: Hi-Speed, full speed and the
 * driver interface. SuperSpeed is in udc_infineon_fx20_ss.c, the fallback from
 * it to Hi-Speed here.
 *
 * The registers are handled by Infineon's USBFXStack: its USBHS controller
 * abstraction layer (cy_usbhs_cal_drv) reports bus events as messages, and
 * its DataWire wrapper (cy_usbhs_dw_wrapper) moves data between SRAM and the
 * controller's endpoint memory. The order of the steps around them follows
 * USBFXStack's own device stack (cy_usb_usbd), which is not used here.
 *
 * Endpoint n OUT uses channel n of DW0, endpoint n IN channel n of DW1, and
 * endpoint 0 goes the same way. A DMA interrupt ends a transfer; a short or
 * zero length OUT packet is reported by the controller, and ends it early.
 * An OUT endpoint is set to NAK when a transfer ends, though a packet may get
 * in before that: see ep_out_pending().
 *
 * The controller does SET_ADDRESS itself and reports it afterwards: the stack
 * is then given an equivalent request, whose status stage it completes.
 */

#define DT_DRV_COMPAT infineon_fx20_udc

#include "udc_infineon_fx20.h"

#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include <cy_trigmux.h>

LOG_MODULE_REGISTER(udc_infineon_fx20, CONFIG_UDC_DRIVER_LOG_LEVEL);

/* The DataWire copies whole words */
BUILD_ASSERT(UDC_BUF_ALIGN >= 4);

#define EP0_MPS       64U
#define EPX_MPS       1024U /* bulk is 512 at High-Speed; the stack sees to that */
#define EPX_MPS_SS    1024U
#define BURST_MAX_SS  16U
#define MAX_PACKETS   256U  /* per transfer, the DataWire's Y loop */
#define MAX_XFER      0x10000U
#define ADDR_TIMEOUT  K_MSEC(100)
#define DMA_SETTLE_US 20U   /* the DataWire copies a packet in a few */
#define DMA_WAIT_US   100U
#define NAK_WAIT_US   50U   /* a packet of 512 bytes, and its DMA, several times over */
#define EPM_FLUSH_US  10U   /* as the controller layer holds a flush */
#define CTRL_WAIT_US  100000U

/* The controller layer logs its progress through this */
void Cy_USBD_AddEvtToLog(cy_stc_usb_usbd_ctxt_t *pUsbdCtxt, uint32_t evtId)
{
	ARG_UNUSED(pUsbdCtxt);
	ARG_UNUSED(evtId);
}

void fx20_post_msg(struct udc_fx20_data *data, const struct fx20_msg *msg)
{
	if (k_msgq_put(&data->msgq, msg, K_NO_WAIT) != 0) {
		LOG_ERR("Event queue full");
	}
}

/* Called by the controller layers from their interrupt handlers */
bool fx20_cal_msg(void *ctx, void *arg)
{
	const struct device *dev = ctx;
	const cy_stc_usb_cal_msg_t *cal_msg = arg;
	const struct fx20_msg msg = {
		.type = cal_msg->type,
		.data = {cal_msg->data[0], cal_msg->data[1]},
	};

	if (msg.type == CY_USB_CAL_MSG_SOF_ITP) {
		udc_submit_sof_event(dev); /* from here: the thread would be late */
		return false;
	}

	fx20_post_msg(udc_get_private(dev), &msg);

	return false;
}

/* Bytes of the counted IN buffer that the host has yet to take */
static uint32_t in_left(const struct udc_fx20_data *data, const unsigned int idx)
{
	return data->cal.pCalBase->DEV_EPI_XFER_CNT[idx];
}

static void udc_fx20_usb_isr(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	uint32_t eps;

	(void)Cy_USBHS_Cal_IntrHandler(&data->cal);

	/*
	 * After the library's handler, which clears the endpoints' flags: the
	 * counter stays at zero, so nothing can be missed.
	 */
	eps = (uint32_t)atomic_get(&data->counting);
	while (eps != 0U) {
		const unsigned int idx = find_lsb_set(eps) - 1U;
		const struct fx20_msg msg = {.type = MSG_SENT, .data = {idx}};

		eps &= ~BIT(idx);
		if (in_left(data, idx) == 0U) {
			atomic_clear_bit(&data->counting, idx);
			fx20_post_msg(data, &msg);
		}
	}
}

/* Interrupt n is DW0 channel n, interrupt NUM_EPS + n is DW1 channel n */
static void udc_fx20_dma_isr(const void *arg)
{
	const struct device *dev = DEVICE_DT_INST_GET(0);
	struct udc_fx20_data *data = udc_get_private(dev);
	const unsigned int n = POINTER_TO_UINT(arg);
	const unsigned int dir = n < NUM_EPS ? DIR_OUT : DIR_IN;
	const unsigned int idx = n % NUM_EPS;
	DW_Type *dw = dir == DIR_OUT ? (DW_Type *)DW0_BASE : (DW_Type *)DW1_BASE;
	const struct fx20_msg msg = {
		.type = MSG_DMA,
		.data = {n, data->ep[dir][idx].seq | (Cy_DMA_Channel_GetStatus(dw, idx) << 8)},
	};

	Cy_DMA_Channel_ClearInterrupt(dw, idx);
	fx20_post_msg(data, &msg);
}

static cy_en_usb_endp_dir_t cal_dir(const uint8_t addr)
{
	return USB_EP_DIR_IS_IN(addr) ? CY_USB_ENDP_DIR_IN : CY_USB_ENDP_DIR_OUT;
}

/* Stop the DMA of an endpoint and forget what it was doing */
static void ep_stop(const struct device *dev, const uint8_t addr)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	struct fx20_ep *ep = fx20_ep_state(dev, addr);
	const unsigned int idx = USB_EP_GET_IDX(addr);
	unsigned int key;

	ep->zlp = false;

	if (data->speed_ss) {
		fx20_ss_ep_stop(dev, addr);
		return;
	}

	if (!ep->dma.valid) {
		return;
	}

	/*
	 * Answer the host with NAK before the DMA is stopped, and let a packet on
	 * the wire end. The DMA of received packets gets done with them in that
	 * time: cut off within one, it would leave the endpoint stuck.
	 */
	if (idx != 0U) {
		(void)Cy_USBHS_Cal_EndpSetClearNak(&data->cal, idx, cal_dir(addr), true);
		k_busy_wait(NAK_WAIT_US);
	}

	key = irq_lock();
	Cy_USBHS_App_ResetEpDma(&ep->dma);
	Cy_USBHS_App_ClearDmaInterrupt(&ep->dma);
	ep->seq++;
	irq_unlock(key);

	if (USB_EP_DIR_IS_IN(addr) && idx != 0U) {
		/*
		 * Cy_USBHS_Cal_FlushEndp() only flushes if a whole packet waits,
		 * which leaves part of one to shift everything sent after it.
		 */
		data->cal.pCalBase->EEPM_ENDPOINT[idx] |= USBHSDEV_EEPM_ENDPOINT_EGRS_FLUSH_EP_Msk;
		k_busy_wait(EPM_FLUSH_US);
		data->cal.pCalBase->EEPM_ENDPOINT[idx] &= ~USBHSDEV_EEPM_ENDPOINT_EGRS_FLUSH_EP_Msk;
		atomic_clear_bit(&data->counting, idx);
		(void)Cy_USBHS_Cal_UpdateXferCount(&data->cal, idx, CY_USB_ENDP_DIR_IN, 0U);
		(void)Cy_USBHS_Cal_EndpSetClearNak(&data->cal, idx, CY_USB_ENDP_DIR_IN, false);
	} else if (USB_EP_DIR_IS_IN(addr)) {
		(void)Cy_USBHS_Cal_FlushEndp(&data->cal, idx, CY_USB_ENDP_DIR_IN);
	}
}

static void ep_dma_setup(const struct device *dev, const uint8_t addr, const uint16_t mps)
{
	const unsigned int idx = USB_EP_GET_IDX(addr);
	DW_Type *dw = USB_EP_DIR_IS_IN(addr) ? (DW_Type *)DW1_BASE : (DW_Type *)DW0_BASE;

	(void)Cy_USBHS_App_EnableEpDmaSet(&fx20_ep_state(dev, addr)->dma, dw, idx, idx,
					  cal_dir(addr), mps);
}

/* Take the queued transfer off the endpoint and report it */
void fx20_buf_done(const struct device *dev, const struct udc_ep_config *const cfg,
		   struct net_buf *buf)
{
	if (USB_EP_DIR_IS_OUT(cfg->addr) && fx20_in_buffer_ram(buf->data)) {
		fx20_evict_read_cache();
	}
	udc_submit_ep_event(dev, buf, 0);
}

void fx20_ep_complete(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct net_buf *buf = udc_buf_get(cfg);

	udc_ep_set_busy(cfg, false);
	if (buf != NULL) {
		fx20_buf_done(dev, cfg, buf);
	}
}

/* Endpoint 0 */

static void ep0_in_start(const struct device *dev, struct net_buf *const buf)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	struct fx20_ep *ep = fx20_ep_state(dev, USB_CONTROL_EP_IN);

	ep->len = MIN(buf->len, MAX_PACKETS * EP0_MPS);
	udc_ep_set_busy(udc_get_ep_cfg(dev, USB_CONTROL_EP_IN), true);
	if (ep->len == 0U) {
		(void)Cy_USBHS_Cal_SendEgressZLP(&data->cal, 0U);
	} else if (!Cy_USBHS_App_QueueWrite(&ep->dma, buf->data, ep->len)) {
		LOG_ERR("Failed to queue ep0 IN");
	}
}

/*
 * Where a zero length packet ends a control read, it has to be asked for as soon
 * as the last data is in the endpoint memory: a later request came after the
 * host's next IN token, which had stalled, and the DMA's interrupt is that late.
 * So wait for the DMA here. Called once the transfer is running and ACKed.
 */
static void ep0_in_zlp(const struct device *dev, struct net_buf *const buf)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, USB_CONTROL_EP_IN);
	struct fx20_ep *ep = fx20_ep_state(dev, USB_CONTROL_EP_IN);
	DW_Type *dw = (DW_Type *)DW1_BASE;

	if (!udc_ep_buf_has_zlp(buf) || buf->len != ep->len) {
		return; /* none, or not with this part of the data */
	}

	Cy_DMA_Channel_SetInterruptMask(dw, 0U, 0U);
	ep->seq++; /* drops an interrupt that came before the mask */
	if (!WAIT_FOR(Cy_DMA_Channel_GetInterruptStatus(dw, 0U) != 0U ||
			      !Cy_DMA_Channel_IsEnabled(dw, 0U),
		      CTRL_WAIT_US, k_busy_wait(1))) {
		LOG_ERR("The host did not read ep0");
		return; /* the next SETUP stops the transfer */
	}
	(void)Cy_USBHS_Cal_SendEgressZLP(&data->cal, 0U);
	Cy_DMA_Channel_ClearInterrupt(dw, 0U);
	udc_ep_buf_clear_zlp(buf);
	net_buf_pull(buf, buf->len);
	fx20_ep_complete(dev, cfg);
}

static void ep0_out_start(const struct device *dev, struct net_buf *const buf)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	struct fx20_ep *ep = fx20_ep_state(dev, USB_CONTROL_EP_OUT);

	ep->len = MIN(net_buf_tailroom(buf), data->ctrl_len);
	udc_ep_set_busy(udc_get_ep_cfg(dev, USB_CONTROL_EP_OUT), true);
	(void)Cy_USBHS_Cal_UpdateXferCount(&data->cal, 0U, CY_USB_ENDP_DIR_OUT, ep->len);
	if (!Cy_USBHS_App_QueueRead(&ep->dma, net_buf_tail(buf), ep->len)) {
		LOG_ERR("Failed to queue ep0 OUT");
	}
}

static void ep0_done(const struct device *dev, const uint8_t addr)
{
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, addr);
	struct fx20_ep *ep = fx20_ep_state(dev, addr);
	struct net_buf *buf = udc_buf_peek(cfg);

	if (buf == NULL || !udc_ep_is_busy(cfg)) {
		return;
	}

	if (USB_EP_DIR_IS_IN(addr)) {
		net_buf_pull(buf, ep->len);
		if (buf->len > 0U) {
			ep0_in_start(dev, buf);
			ep0_in_zlp(dev, buf);
			return;
		}
	} else {
		net_buf_add(buf, ep->len);
	}

	fx20_ep_complete(dev, cfg);
}

static void ep0_ack(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	if (data->speed_ss) {
		fx20_ss_ep0_ack(dev);
	} else {
		(void)Cy_USBHS_Cal_SendAckSetupDataStatusStage(&data->cal);
	}
}

/*
 * One ACK lets a control transfer's data and status stages run, and it is given
 * when the data stage is armed, or for a request without data at the status
 * stage. A second one for the status stage could come after the host's next
 * SETUP, and would acknowledge that before its data is taken.
 */
static int ep0_enqueue(const struct device *dev, struct udc_ep_config *const cfg,
		       struct net_buf *const buf)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	const struct udc_buf_info *bi = udc_get_buf_info(buf);

	if (bi->status) {
		if (cfg->addr == USB_CONTROL_EP_IN) {
			if (data->addr_pending) {
				/* The controller did this request itself */
				data->addr_pending = false;
				k_sem_give(&data->addr_sem);
			} else if (data->ctrl_len == 0U) {
				ep0_ack(dev);
			}
		}
		return udc_submit_ep_event(dev, buf, 0);
	}

	udc_buf_put(cfg, buf);
	if (!bi->data) {
		return 0;
	}

	if (data->speed_ss) {
		fx20_ss_ep0_start(dev, cfg->addr);
		ep0_ack(dev);
	} else if (cfg->addr == USB_CONTROL_EP_IN) {
		ep0_in_start(dev, buf);
		ep0_ack(dev);
		if (fx20_ep_state(dev, cfg->addr)->len == 0U) {
			fx20_ep_complete(dev, cfg);
		} else {
			ep0_in_zlp(dev, buf);
		}
	} else {
		ep0_out_start(dev, buf);
		ep0_ack(dev);
	}

	return 0;
}

/* Data endpoints */

static void ep_next(const struct device *dev, struct udc_ep_config *const cfg);

/*
 * Copy a short packet behind what a transfer has, and return the transfer's
 * length. The DMA is waited for, not left to its interrupt: a SETUP packet that
 * the host sent after this data must not reach the stack before it.
 */
static uint32_t ep_read_short(const struct device *dev, const unsigned int idx, const uint32_t size)
{
	struct fx20_ep *ep = fx20_ep_state(dev, idx);
	DW_Type *dw = (DW_Type *)DW0_BASE;
	/* Bytes received; queues a transfer for those of the short packet */
	const uint32_t total = Cy_USBHS_App_ReadShortPacket(&ep->dma, size);

	if (size == 0U) {
		return total;
	}

	Cy_DMA_Channel_SetInterruptMask(dw, idx, 0U);
	(void)Cy_TrigMux_SwTrigger(TRIG_IN_MUX_0_USBHSDEV_TR_OUT0 + idx, CY_TRIGGER_TWO_CYCLES);
	if (!WAIT_FOR(Cy_DMA_Channel_GetInterruptStatus(dw, idx) != 0U, DMA_WAIT_US,
		      k_busy_wait(1)) ||
	    Cy_DMA_Channel_GetStatus(dw, idx) != CY_DMA_INTR_CAUSE_COMPLETION) {
		LOG_ERR("DMA of a short packet failed on ep 0x%02x", idx);
	}
	Cy_DMA_Channel_ClearInterrupt(dw, idx);

	return total;
}

/*
 * The controller takes up to two packets into its endpoint memory whether a
 * transfer is running or not. A full one then waits for the DMA by itself. A
 * short or zero length one needs the driver: it is remembered until a transfer
 * can take it, and the endpoint NAKs until then.
 */
static void ep_out_pending(const struct device *dev, const unsigned int idx)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, idx);
	struct fx20_ep *ep = fx20_ep_state(dev, idx);
	struct net_buf *buf = udc_buf_peek(cfg);
	uint32_t size;

	if (!ep->pending || buf == NULL || !udc_ep_is_busy(cfg)) {
		return;
	}

	/*
	 * A full packet ahead of it has to reach the buffer first. An
	 * isochronous transfer of one packet a microframe has none.
	 */
	if (!is_iso(cfg) || USB_MPS_ADDITIONAL_TRANSACTIONS(cfg->mps) != 0U) {
		k_busy_wait(DMA_SETTLE_US);
	}
	if (!Cy_DMA_Channel_IsEnabled((DW_Type *)DW0_BASE, idx)) {
		return; /* that filled the buffer: it goes to the next transfer */
	}

	ep->pending = false;
	(void)Cy_USBHS_Cal_EndpSetClearNak(&data->cal, idx, CY_USB_ENDP_DIR_OUT, true);
	size = MIN(ep->pending_size, ep->len);
	if (size != ep->pending_size) {
		LOG_ERR("Buffer of ep 0x%02x too small for a packet", idx);
	}
	net_buf_add(buf, ep_read_short(dev, idx, size));
	if (size == 0U) {
		ep->seq++;
		(void)Cy_USBHS_Cal_ClearZlpSlpIntrEnableMask(&data->cal, idx, CY_USB_ENDP_DIR_OUT,
							     true);
	}
	/* A short packet ends a transfer, however much room is left */
	fx20_ep_complete(dev, cfg);
	ep_next(dev, cfg);
}

/* Start the next queued transfer, if the endpoint is free */
/*
 * The transfer is done, and the next one may follow, only when the packet is
 * reported sent: see in_zlp_sent().
 */
static void send_zlp(const struct device *dev, const uint8_t addr)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	fx20_ep_state(dev, addr)->zlp = true;
	(void)Cy_USBHS_Cal_SendEgressZLP(&data->cal, USB_EP_GET_IDX(addr));
}

static void ep_next(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	const unsigned int idx = USB_EP_GET_IDX(cfg->addr);
	struct fx20_ep *ep = fx20_ep_state(dev, cfg->addr);
	const uint32_t mps = USB_MPS_EP_SIZE(cfg->mps);
	/* An isochronous transfer is a microframe's worth */
	const bool single = USB_EP_DIR_IS_IN(cfg->addr) && !IS_ALIGNED(mps, 4);
	const uint32_t max = is_iso(cfg) ? USB_MPS_TO_TPL(cfg->mps)
			     : single    ? mps
					 : MIN(MAX_PACKETS * mps, MAX_XFER);
	struct net_buf *buf;
	bool queued;

	while (!udc_ep_is_busy(cfg) && !cfg->stat.halted) {
		buf = udc_buf_peek(cfg);
		if (buf == NULL) {
			return;
		}

		if (USB_EP_DIR_IS_IN(cfg->addr)) {
			ep->len = MIN(buf->len, max);
			if (ep->len == 0U) {
				udc_ep_buf_clear_zlp(buf);
				udc_ep_set_busy(cfg, true);
				send_zlp(dev, cfg->addr);
				return;
			}
			udc_ep_set_busy(cfg, true);
			if (is_intr(cfg) && !atomic_test_bit(&data->counting, idx)) {
				(void)Cy_USBHS_Cal_UpdateXferCount(&data->cal, idx,
								   CY_USB_ENDP_DIR_IN, buf->len);
				atomic_set_bit(&data->counting, idx);
			}
			queued = Cy_USBHS_App_QueueWrite(&ep->dma, buf->data, ep->len);
		} else {
			ep->len = MIN(net_buf_tailroom(buf), max);
			if (ep->len >= mps) {
				ep->len = ROUND_DOWN(ep->len, mps);
			}
			udc_ep_set_busy(cfg, true);
			(void)Cy_USBHS_Cal_UpdateXferCount(&data->cal, idx, CY_USB_ENDP_DIR_OUT,
							   ROUND_UP(ep->len, mps));
			queued = Cy_USBHS_App_QueueRead(&ep->dma, net_buf_tail(buf), ep->len);
			if (!ep->pending) {
				(void)Cy_USBHS_Cal_EndpSetClearNak(&data->cal, idx,
								   CY_USB_ENDP_DIR_OUT, false);
			}
		}
		if (!queued) {
			LOG_ERR("Failed to queue ep 0x%02x", cfg->addr);
		} else if (USB_EP_DIR_IS_OUT(cfg->addr)) {
			ep_out_pending(dev, idx);
		}
		return;
	}
}

static void ep_done(const struct device *dev, const uint8_t addr)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, addr);
	struct fx20_ep *ep = fx20_ep_state(dev, addr);
	const unsigned int idx = USB_EP_GET_IDX(addr);
	struct net_buf *buf = udc_buf_peek(cfg);

	if (buf == NULL || !udc_ep_is_busy(cfg)) {
		return;
	}

	if (USB_EP_DIR_IS_IN(addr)) {
		net_buf_pull(buf, ep->len);
		if (buf->len > 0U) {
			udc_ep_set_busy(cfg, false);
			ep_next(dev, cfg);
			return;
		}
		if (udc_ep_buf_has_zlp(buf)) {
			udc_ep_buf_clear_zlp(buf);
			send_zlp(dev, addr);
			return;
		}
		/*
		 * It is in the endpoint memory now. That is enough for bulk and
		 * isochronous, where the next one has to follow it in. An
		 * interrupt transfer is done only when the host has it, as its
		 * sender paces itself by that.
		 */
		if (is_intr(cfg) && in_left(data, idx) != 0U) {
			return;
		}
		atomic_clear_bit(&data->counting, idx);
	} else {
		(void)Cy_USBHS_Cal_EndpSetClearNak(&data->cal, idx, CY_USB_ENDP_DIR_OUT, true);
		net_buf_add(buf, ep->len);
		if (!is_iso(cfg) && net_buf_tailroom(buf) > 0U) {
			/*
			 * Only full packets so far: go on, also when less than
			 * a packet of room is left, as a buffer need not be a
			 * multiple of the packet size.
			 */
			udc_ep_set_busy(cfg, false);
			ep_next(dev, cfg);
			return;
		}
	}

	fx20_ep_complete(dev, cfg);
	ep_next(dev, cfg);
}

/* A short packet, or with size 0 a zero length one, on an OUT endpoint */
static void ep_out_short(const struct device *dev, const unsigned int idx, const uint16_t size)
{
	struct fx20_ep *ep;

	if (idx == 0U) {
		/* Endpoint 0's DMA waits for this trigger to take a short packet */
		if (size != 0U) {
			(void)Cy_TrigMux_SwTrigger(TRIG_IN_MUX_0_USBHSDEV_TR_OUT0,
						   CY_TRIGGER_TWO_CYCLES);
		}
		return;
	}

	LOG_DBG("short packet of %u bytes on ep 0x%02x", size, idx);
	ep = fx20_ep_state(dev, idx);
	if (ep->pending) {
		LOG_ERR("Lost a short packet on ep 0x%02x", idx);
	}
	ep->pending = true;
	ep->pending_size = size;
	ep_out_pending(dev, idx);
}

/* Bus events */

/*
 * The reset interrupt fires for as long as the host holds the bus in reset,
 * unless a Hi-Speed handshake ends that: thousands of times at full speed. It
 * stays off from the first one until the host talks, and this turns it on.
 */
static void reset_intr_on(struct udc_fx20_data *data)
{
	USBHSDEV_Type *regs = data->cal.pCalBase;
	const unsigned int key = irq_lock();

	if ((regs->DEV_CTL_INTR_MASK & USBHSDEV_DEV_CTL_INTR_URESET) == 0U) {
		regs->DEV_CTL_INTR = USBHSDEV_DEV_CTL_INTR_URESET;
		regs->DEV_CTL_INTR_MASK |= USBHSDEV_DEV_CTL_INTR_URESET;
	}
	irq_unlock(key);
}

static void handle_bus_reset(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	cy_stc_usb_endp_config_t ep0 = {
		.endpType = CY_USB_ENDP_TYPE_CTRL,
		.endpDirection = CY_USB_ENDP_DIR_IN,
		.valid = true,
		.maxPktSize = EP0_MPS,
	};
	unsigned int key;

	if (udc_is_suspended(dev)) {
		udc_set_suspended(dev, false);
	}

	for (unsigned int i = 0; i < NUM_EPS; i++) {
		ep_stop(dev, i);
		ep_stop(dev, USB_EP_DIR_IN | i);
		fx20_ep_state(dev, i)->pending = false;
	}
	(void)Cy_USBHS_Cal_FlushAllEndp(&data->cal, true, true);

	(void)Cy_USBHS_Cal_EndpConfig(&data->cal, ep0);
	ep_dma_setup(dev, USB_CONTROL_EP_OUT, EP0_MPS);
	ep_dma_setup(dev, USB_CONTROL_EP_IN, EP0_MPS);
	/* The controller takes the end of an OUT transfer as an edge */
	(void)Cy_TrigMux_Connect(TRIG_IN_MUX_8_PDMA0_TR_OUT0, TRIG_OUT_MUX_8_USBHSDEV_TR_IN0, false,
				 TRIGGER_TYPE_EDGE);
	udc_ep_set_busy(udc_get_ep_cfg(dev, USB_CONTROL_EP_OUT), false);
	udc_ep_set_busy(udc_get_ep_cfg(dev, USB_CONTROL_EP_IN), false);

	data->speed_hs = false;
	data->speed_ss = false;
	data->addr_pending = false;
	/* HandleReset turns the reset interrupt on again: see reset_intr_on() */
	key = irq_lock();
	(void)Cy_USBHS_Cal_HandleReset(&data->cal);
	data->cal.pCalBase->DEV_CTL_INTR_MASK &= ~USBHSDEV_DEV_CTL_INTR_URESET;
	irq_unlock(key);

	/*
	 * Tell the stack now, as a full speed reset: it takes finished
	 * transfers, a SETUP packet among them, ahead of other events, and a
	 * reset told along with SET_ADDRESS would undo the address. A Hi-Speed
	 * handshake tells it again, as the speed decides the descriptors.
	 */
	(void)udc_submit_event(dev, UDC_EVT_RESET, 0);
}

/*
 * Returns with the driver unlocked and locked again: the stack completes the
 * status stage from its own thread.
 */
static void handle_set_address(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	struct usb_setup_packet set_addr = {
		.bmRequestType = 0x00,
		.bRequest = USB_SREQ_SET_ADDRESS,
	};
	uint8_t addr = 0U;

	if (data->speed_ss) {
		addr = fx20_ss_address(dev);
	} else {
		(void)Cy_USBHS_Cal_GetDevAddress(&data->cal, &addr);
		reset_intr_on(data);
	}
	LOG_DBG("address %u", addr);
	set_addr.wValue = sys_cpu_to_le16(addr);

	k_sem_reset(&data->addr_sem);
	data->addr_pending = true;
	udc_setup_received(dev, &set_addr);

	udc_unlock_internal(dev);
	if (k_sem_take(&data->addr_sem, ADDR_TIMEOUT) != 0) {
		LOG_WRN("The stack did not complete SET_ADDRESS");
	}
	udc_lock_internal(dev, K_FOREVER);
}

void fx20_handle_setup(const struct device *dev, const uint32_t dat[2])
{
	struct udc_fx20_data *data = udc_get_private(dev);
	uint8_t setup[8];

	sys_put_le32(dat[0], &setup[0]);
	sys_put_le32(dat[1], &setup[4]);

	/* The controller does not end a stall of endpoint 0 by itself */
	if (!data->speed_ss) {
		reset_intr_on(data);
		(void)Cy_USBHS_Cal_EndpSetClearStall(&data->cal, 0U, CY_USB_ENDP_DIR_IN, false);
		fx20_ss_usb2_setup(dev);
	}
	/* The stack drops what it had queued; stop the hardware to match */
	if (udc_ep_is_busy(udc_get_ep_cfg(dev, USB_CONTROL_EP_IN))) {
		ep_stop(dev, USB_CONTROL_EP_IN);
	}
	if (udc_ep_is_busy(udc_get_ep_cfg(dev, USB_CONTROL_EP_OUT))) {
		ep_stop(dev, USB_CONTROL_EP_OUT);
	}

	data->ctrl_len = sys_get_le16(&setup[6]);
	LOG_DBG("setup %02x %02x %04x %04x %04x", setup[0], setup[1], sys_get_le16(&setup[2]),
		sys_get_le16(&setup[4]), data->ctrl_len);
	udc_setup_received(dev, setup);
}

/* The host took the last of an IN buffer */
static void in_sent(const struct device *dev, const unsigned int idx)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, USB_EP_DIR_IN | idx);
	struct net_buf *buf = udc_buf_peek(cfg);

	/* Else this is late, or the message of the DMA is still to come */
	if (buf == NULL || buf->len > 0U || !udc_ep_is_busy(cfg) || in_left(data, idx) != 0U ||
	    fx20_ep_state(dev, USB_EP_DIR_IN | idx)->zlp) {
		return;
	}
	fx20_ep_complete(dev, cfg);
	ep_next(dev, cfg);
}

/* A zero-length packet has gone out: its transfer is done */
static void in_zlp_sent(const struct device *dev, const unsigned int idx)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, USB_EP_DIR_IN | idx);
	struct fx20_ep *ep = fx20_ep_state(dev, USB_EP_DIR_IN | idx);

	if (!ep->zlp) {
		return;
	}
	ep->zlp = false;
	atomic_clear_bit(&data->counting, idx);
	fx20_ep_complete(dev, cfg);
	ep_next(dev, cfg);
}

static void handle_dma(const struct device *dev, const uint32_t dat[2])
{
	const unsigned int dir = dat[0] < NUM_EPS ? DIR_OUT : DIR_IN;
	const unsigned int idx = dat[0] % NUM_EPS;
	const uint8_t addr = (dir == DIR_IN ? USB_EP_DIR_IN : 0U) | idx;
	const uint32_t cause = dat[1] >> 8;
	struct fx20_ep *ep = fx20_ep_state(dev, addr);

	if (ep->seq != (uint8_t)dat[1]) {
		return; /* the transfer was aborted meanwhile */
	}
	if (cause == CY_DMA_INTR_CAUSE_ACTIVE_CH_DISABLED) {
		return; /* from stopping a channel that was at work */
	}
	if (cause != CY_DMA_INTR_CAUSE_COMPLETION) {
		LOG_ERR("DMA error %u on ep 0x%02x", cause, addr);
		return;
	}

	LOG_DBG("DMA done on ep 0x%02x", addr);
	if (idx == 0U) {
		ep0_done(dev, addr);
	} else {
		ep_done(dev, addr);
	}
}

static void udc_fx20_thread(void *p1, void *p2, void *p3)
{
	const struct device *dev = p1;
	struct udc_fx20_data *data = udc_get_private(dev);
	struct fx20_msg msg;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		(void)k_msgq_get(&data->msgq, &msg, K_FOREVER);
		udc_lock_internal(dev, K_FOREVER);

		switch (msg.type) {
		case CY_USB_CAL_MSG_RESET:
			handle_bus_reset(dev);
			fx20_ss_usb2_reset(dev);
			break;
		case CY_USB_CAL_MSG_HSGRANT:
			data->speed_hs = true;
			reset_intr_on(data);
			(void)udc_submit_event(dev, UDC_EVT_RESET, 0);
			break;
		case CY_USB_CAL_MSG_SUDAV:
			fx20_handle_setup(dev, msg.data);
			break;
		case CY_USB_CAL_MSG_SETADDR:
			handle_set_address(dev);
			break;
		case CY_USB_CAL_MSG_OUT_SLP:
			ep_out_short(dev, msg.data[0], msg.data[1]);
			break;
		case CY_USB_CAL_MSG_OUT_ZLP:
			ep_out_short(dev, msg.data[0], 0U);
			break;
		case CY_USB_CAL_MSG_SUSP:
			if (!udc_is_suspended(dev)) {
				udc_set_suspended(dev, true);
				udc_submit_event(dev, UDC_EVT_SUSPEND, 0);
			}
			break;
		case CY_USB_CAL_MSG_RESUME_START:
		case CY_USB_CAL_MSG_RESUME_END:
			if (udc_is_suspended(dev)) {
				udc_set_suspended(dev, false);
				udc_submit_event(dev, UDC_EVT_RESUME, 0);
			}
			break;
		case MSG_SENT:
			in_sent(dev, msg.data[0]);
			break;
		case CY_USB_CAL_MSG_IN_ZLP:
			if (!data->speed_ss) {
				in_zlp_sent(dev, msg.data[0] & ~CY_USBD_ENDP_DIR_MASK);
			}
			break;
		case MSG_DMA:
			handle_dma(dev, msg.data);
			break;
		default:
			fx20_ss_msg(dev, &msg);
			break;
		}

		udc_unlock_internal(dev);
	}
}

/* The driver interface */

static void ep_kick(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	if (data->speed_ss) {
		fx20_ss_ep_next(dev, cfg);
	} else {
		ep_next(dev, cfg);
	}
}

static int udc_fx20_ep_enqueue(const struct device *dev, struct udc_ep_config *const cfg,
			       struct net_buf *buf)
{
	if (USB_EP_GET_IDX(cfg->addr) == 0U) {
		return ep0_enqueue(dev, cfg, buf);
	}

	udc_buf_put(cfg, buf);
	ep_kick(dev, cfg);

	return 0;
}

static int udc_fx20_ep_dequeue(const struct device *dev, struct udc_ep_config *const cfg)
{
	ep_stop(dev, cfg->addr);
	udc_ep_cancel_queued(dev, cfg);
	udc_ep_set_busy(cfg, false);

	return 0;
}

static int udc_fx20_ep_enable(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	const unsigned int idx = USB_EP_GET_IDX(cfg->addr);
	const bool periodic = is_iso(cfg) || is_intr(cfg);
	const cy_stc_usb_endp_config_t ep = {
		/* The controller layer numbers the types as USB does */
		.endpType = (cy_en_usb_endp_type_t)(cfg->attributes & USB_EP_TRANSFER_TYPE_MASK),
		.endpDirection = cal_dir(cfg->addr),
		.valid = true,
		.allowNakTillDmaRdy = USB_EP_DIR_IS_OUT(cfg->addr),
		.endpNumber = idx,
		.maxPktSize = USB_MPS_EP_SIZE(cfg->mps),
		.isoPkts = periodic ? USB_MPS_ADDITIONAL_TRANSACTIONS(cfg->mps) + 1U : 0U,
	};

	if (idx == 0U) {
		return 0;
	}

	if (data->speed_ss) {
		return fx20_ss_ep_enable(dev, cfg);
	}

	/*
	 * The DataWire moves 32-bit words. An IN packet of any size still works,
	 * one to a transfer; an OUT one would spill into the buffer.
	 */
	if (USB_EP_DIR_IS_OUT(cfg->addr) && !IS_ALIGNED(cfg->mps, 4)) {
		LOG_ERR("Packet size %u of ep 0x%02x is not a multiple of 4", cfg->mps, cfg->addr);
		return -ENOTSUP;
	}

	if (Cy_USBHS_Cal_EndpConfig(&data->cal, ep) != CY_USB_CAL_STATUS_SUCCESS) {
		return -EIO;
	}
	ep_dma_setup(dev, cfg->addr, ROUND_UP(USB_MPS_EP_SIZE(cfg->mps), 4));
	if (USB_EP_DIR_IS_IN(cfg->addr) && is_intr(cfg)) {
		data->cal.pCalBase->DEV_EPI_CS[idx] |= USBHSDEV_DEV_EPI_CS_DONE_MASK_Msk;
	}
	if (USB_EP_DIR_IS_OUT(cfg->addr)) {
		(void)Cy_USBHS_Cal_EndpSetClearNak(&data->cal, idx, CY_USB_ENDP_DIR_OUT, true);
	}
	/* Ends a stall, and resets the data toggle */
	(void)Cy_USBHS_Cal_EndpSetClearStall(&data->cal, idx, cal_dir(cfg->addr), false);

	return 0;
}

static int udc_fx20_ep_disable(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	const unsigned int idx = USB_EP_GET_IDX(cfg->addr);
	const cy_stc_usb_endp_config_t ep = {
		.endpType = (cy_en_usb_endp_type_t)(cfg->attributes & USB_EP_TRANSFER_TYPE_MASK),
		.endpDirection = cal_dir(cfg->addr),
		.valid = false,
		.endpNumber = idx,
		.maxPktSize = USB_MPS_EP_SIZE(cfg->mps),
	};
	struct fx20_ep *state = fx20_ep_state(dev, cfg->addr);

	if (idx == 0U) {
		return 0;
	}

	if (data->speed_ss) {
		return fx20_ss_ep_disable(dev, cfg);
	}

	ep_stop(dev, cfg->addr);
	if (state->pending) {
		state->pending = false;
		(void)Cy_USBHS_Cal_FlushEndp(&data->cal, idx, CY_USB_ENDP_DIR_OUT);
	}
	if (state->dma.valid) {
		(void)Cy_USBHS_App_DisableEpDmaSet(&state->dma);
	}

	return Cy_USBHS_Cal_EndpConfig(&data->cal, ep) == CY_USB_CAL_STATUS_SUCCESS ? 0 : -EIO;
}

static int udc_fx20_ep_set_halt(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	const unsigned int idx = USB_EP_GET_IDX(cfg->addr);

	if (data->speed_ss) {
		return fx20_ss_ep_halt(dev, cfg, true);
	}

	if (Cy_USBHS_Cal_EndpSetClearStall(&data->cal, idx, cal_dir(cfg->addr), true) !=
	    CY_USB_CAL_STATUS_SUCCESS) {
		return -EIO;
	}
	/* A stall of endpoint 0 lasts until the next SETUP packet */
	if (idx != 0U) {
		cfg->stat.halted = true;
	}

	return 0;
}

static int udc_fx20_ep_clear_halt(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_fx20_data *data = udc_get_private(dev);
	const unsigned int idx = USB_EP_GET_IDX(cfg->addr);

	if (idx == 0U) {
		return 0;
	}

	if (data->speed_ss) {
		return fx20_ss_ep_halt(dev, cfg, false);
	}

	if (Cy_USBHS_Cal_EndpSetClearStall(&data->cal, idx, cal_dir(cfg->addr), false) !=
	    CY_USB_CAL_STATUS_SUCCESS) {
		return -EIO;
	}
	cfg->stat.halted = false;
	ep_next(dev, cfg);

	return 0;
}

static int udc_fx20_set_address(const struct device *dev, const uint8_t addr)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(addr);

	return 0; /* the controller did it itself */
}

/*
 * Remote wakeup at USB 2.0 only. USBFXStack cannot start an exit from U3
 * either: asked to (LNK_DEVICE_POWER_CONTROL.EXIT_LP), the CAL's link
 * interrupt waited for ever for the bit to clear, with a Mac as host.
 */
static int udc_fx20_host_wakeup(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	if (!udc_is_suspended(dev)) {
		return -ENOTSUP;
	}

	if (data->speed_ss) {
		return fx20_ss_wakeup(dev);
	}

	/* Resume signalling for 12 ms, then the host takes over */
	(void)Cy_USBHS_Cal_SignalRemotWakup(&data->cal, true);
	k_msleep(12);
	(void)Cy_USBHS_Cal_SignalRemotWakup(&data->cal, false);

	return 0;
}

/* USB 2.0 electrical tests; SuperSpeed has Compliance Mode, which the link enters by itself */
static int udc_fx20_test_mode(const struct device *dev, const uint8_t mode, const bool dryrun)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	if (data->speed_ss || mode < USB_SFS_TEST_MODE_J || mode > USB_SFS_TEST_MODE_PACKET) {
		return -ENOTSUP;
	}

	/* The selectors and the library's values are the same */
	if (!dryrun && Cy_USBHS_Cal_SetTestMode(&data->cal, (cy_en_usbhs_cal_test_mode_t)mode) !=
			       CY_USB_CAL_STATUS_SUCCESS) {
		return -EIO;
	}

	return 0;
}

static enum udc_bus_speed udc_fx20_device_speed(const struct device *dev)
{
	const struct udc_fx20_data *data = udc_get_private(dev);

	if (data->speed_ss) {
		return UDC_BUS_SPEED_SS;
	}

	return data->speed_hs ? UDC_BUS_SPEED_HS : UDC_BUS_SPEED_FS;
}

void fx20_hs_connect(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	irq_enable(DT_INST_IRQN(0));
	/* No L1 sleep: it is not handled */
	(void)Cy_USBHS_Cal_LpmSetClearNYET(&data->cal, true);
	/* Without Hi-Speed in the capabilities the controller must not chirp */
	(void)Cy_USBHS_Cal_SetControllerSpeed(&data->cal, udc_caps(dev).hs ? CY_USBD_USB_DEV_HS
									   : CY_USBD_USB_DEV_FS);
	(void)Cy_USBHS_Cal_ClearAllDevCtrlIntr(&data->cal);
	(void)Cy_USBHS_Cal_EnableReqDevCtrlIntr(&data->cal);
	(void)Cy_USBHS_Cal_EnableCtrlSlpIntr(&data->cal);
	Cy_USBHS_Cal_SOFIntrUpdate(&data->cal, IS_ENABLED(CONFIG_UDC_ENABLE_SOF));
	(void)Cy_USBHS_Cal_ConnUsbPins(&data->cal);
	data->hs_connected = true;
}

void fx20_hs_disconnect(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	(void)Cy_USBHS_Cal_DisconUsbPins(&data->cal);
	(void)Cy_USBHS_Cal_DisableAllDevCtrlIntr(&data->cal);
	irq_disable(DT_INST_IRQN(0));
	for (unsigned int i = 0; i < NUM_EPS; i++) {
		ep_stop(dev, i);
		ep_stop(dev, USB_EP_DIR_IN | i);
		fx20_ep_state(dev, i)->pending = false;
	}
	data->hs_connected = false;
}

static int udc_fx20_enable(const struct device *dev)
{
	Cy_DMA_Enable((DW_Type *)DW0_BASE);
	Cy_DMA_Enable((DW_Type *)DW1_BASE);

	if (udc_caps(dev).ss) {
		fx20_ss_start(dev); /* Hi-Speed follows if that fails */
	} else {
		fx20_hs_connect(dev);
	}

	return 0;
}

static int udc_fx20_disable(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	fx20_ss_disconnect(dev);
	if (data->hs_connected) {
		fx20_hs_disconnect(dev);
	}
	k_msgq_purge(&data->msgq);

	return 0;
}

/* A plug goes in and out with bounces */
#define VBUS_DEBOUNCE K_MSEC(20)

static void vbus_work_handler(struct k_work *work)
{
	struct udc_fx20_data *data =
		CONTAINER_OF(k_work_delayable_from_work(work), struct udc_fx20_data, vbus_work);
	const struct udc_fx20_config *config = data->dev->config;
	const bool vbus = gpio_pin_get_dt(&config->vbus) > 0;

	if (vbus != data->vbus) {
		data->vbus = vbus;
		udc_submit_event(data->dev, vbus ? UDC_EVT_VBUS_READY : UDC_EVT_VBUS_REMOVED, 0);
	}
}

static void vbus_changed(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	struct udc_fx20_data *data = CONTAINER_OF(cb, struct udc_fx20_data, vbus_cb);

	ARG_UNUSED(port);
	ARG_UNUSED(pins);
	k_work_reschedule(&data->vbus_work, VBUS_DEBOUNCE);
}

static int vbus_init(const struct device *dev)
{
	const struct udc_fx20_config *config = dev->config;
	struct udc_fx20_data *data = udc_get_private(dev);
	int err;

	if (config->vbus.port == NULL) {
		return 0;
	}
	if (!gpio_is_ready_dt(&config->vbus)) {
		return -ENODEV;
	}

	gpio_init_callback(&data->vbus_cb, vbus_changed, BIT(config->vbus.pin));
	err = gpio_pin_configure_dt(&config->vbus, GPIO_INPUT);
	if (err == 0) {
		err = gpio_add_callback_dt(&config->vbus, &data->vbus_cb);
	}
	if (err == 0) {
		err = gpio_pin_interrupt_configure_dt(&config->vbus, GPIO_INT_EDGE_BOTH);
	}
	if (err != 0) {
		return err;
	}

	/* Tell the stack if a host is there already */
	data->vbus = false;
	(void)k_work_reschedule(&data->vbus_work, K_NO_WAIT);

	return 0;
}

static void vbus_shutdown(const struct device *dev)
{
	const struct udc_fx20_config *config = dev->config;
	struct udc_fx20_data *data = udc_get_private(dev);
	struct k_work_sync sync;

	if (config->vbus.port == NULL) {
		return;
	}

	(void)gpio_pin_interrupt_configure_dt(&config->vbus, GPIO_INT_DISABLE);
	(void)gpio_remove_callback_dt(&config->vbus, &data->vbus_cb);
	(void)k_work_cancel_delayable_sync(&data->vbus_work, &sync);
}

static int udc_fx20_init(const struct device *dev)
{
	const struct udc_fx20_config *config = dev->config;
	struct udc_fx20_data *data = udc_get_private(dev);

	/* Also powers the PHY, without which the SuperSpeed PLL does not lock */
	data->cal.pCalBase = &config->base->USBHSDEV;
	data->cal.pPhyBase = &config->base->USBHSPHY;
	Cy_USBHS_Cal_Init(&data->cal, (void *)dev, fx20_cal_msg);
	if (data->cal.clkSrcType == USB2REF_CLK_SRC_UNKNOWN) {
		LOG_ERR("The USB PHY's PLL did not lock");
		return -EIO;
	}
	LOG_INF("PHY PLL locked to the %s",
		data->cal.clkSrcType == USB2REF_CLK_SRC_ECO ? "crystal" : "external clock");

	if (udc_ep_enable_internal(dev, USB_CONTROL_EP_OUT, USB_EP_TYPE_CONTROL, EP0_MPS, 0) ||
	    udc_ep_enable_internal(dev, USB_CONTROL_EP_IN, USB_EP_TYPE_CONTROL, EP0_MPS, 0)) {
		LOG_ERR("Failed to enable the control endpoint");
		return -EIO;
	}

	config->irq_config();

	if (udc_caps(dev).ss && fx20_ss_init(dev) != 0) {
		LOG_ERR("Failed to set up SuperSpeed");
		return -EIO;
	}

	if (vbus_init(dev) != 0) {
		LOG_ERR("Failed to set up VBUS detection");
		return -EIO;
	}

	return 0;
}

static int udc_fx20_shutdown(const struct device *dev)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	vbus_shutdown(dev);

	if (udc_ep_disable_internal(dev, USB_CONTROL_EP_OUT) ||
	    udc_ep_disable_internal(dev, USB_CONTROL_EP_IN)) {
		LOG_ERR("Failed to disable the control endpoint");
		return -EIO;
	}
	(void)Cy_USBHS_Cal_DeinitPLL(&data->cal);
	/*
	 * Keep the bus off for a while. Set up again at once, as the DFU sample
	 * does to change modes, the chip hung: the library waits in the link
	 * interrupt, without a limit, for the SuperSpeed PHY to lock. 20 ms was
	 * enough in the tests, 10 ms was not always.
	 */
	k_msleep(100);

	return 0;
}

static int register_ep(const struct device *dev, struct udc_ep_config *const cfg,
		       const uint8_t addr)
{
	cfg->addr = addr;
	cfg->caps.in = USB_EP_DIR_IS_IN(addr);
	cfg->caps.out = USB_EP_DIR_IS_OUT(addr);
	if (USB_EP_GET_IDX(addr) == 0U) {
		cfg->caps.control = 1;
		cfg->caps.mps = EP0_MPS;
	} else {
		cfg->caps.bulk = 1;
		cfg->caps.interrupt = 1;
		cfg->caps.iso = 1;
		/* Up to 3 packets per microframe, on EP3 and EP7 only, as the FX3 */
		cfg->caps.high_bandwidth =
			USB_EP_GET_IDX(addr) == 3U || USB_EP_GET_IDX(addr) == 7U;
		if (udc_caps(dev).ss) {
			cfg->caps.mps = EPX_MPS_SS;
			cfg->caps.ss_max_burst = BURST_MAX_SS;
#ifdef CONFIG_UDC_INFINEON_FX20_SUPERSPEED
			cfg->caps.ss_max_streams = CONFIG_UDC_INFINEON_FX20_MAX_STREAMS;
#endif
		} else {
			cfg->caps.mps = EPX_MPS;
		}
	}

	return udc_register_ep(dev, cfg);
}

static int udc_fx20_preinit(const struct device *dev)
{
	const struct udc_fx20_config *config = dev->config;
	struct udc_fx20_data *data = udc_get_private(dev);
	struct udc_data *udc = dev->data;
	int err = 0;

	k_mutex_init(&udc->mutex);
	k_sem_init(&data->addr_sem, 0, 1);
	k_msgq_init(&data->msgq, data->msgq_buf, sizeof(struct fx20_msg),
		    sizeof(data->msgq_buf) / sizeof(struct fx20_msg));

	/* The index in the binding's list: low, full, high, super, super+ */
	udc->caps.hs = DT_INST_ENUM_IDX_OR(0, maximum_speed, 4) >= 2;
	udc->caps.ss = IS_ENABLED(CONFIG_UDC_INFINEON_FX20_SUPERSPEED) &&
		       DT_INST_ENUM_IDX_OR(0, maximum_speed, 4) >= 3;
	udc->caps.ssp = udc->caps.ss && DT_INST_ENUM_IDX_OR(0, maximum_speed, 4) >= 4;
	udc->caps.mps0 = UDC_MPS0_64;
	udc->caps.out_ack = true;
	udc->caps.addr_before_status = true;
	udc->caps.rwup = true;
	data->dev = dev;
	k_work_init_delayable(&data->vbus_work, vbus_work_handler);
	udc->caps.can_detect_vbus = config->vbus.port != NULL;

	for (unsigned int i = 0; i < NUM_EPS && err == 0; i++) {
		err = register_ep(dev, &config->ep_out[i], i);
		if (err == 0) {
			err = register_ep(dev, &config->ep_in[i], USB_EP_DIR_IN | i);
		}
	}
	if (err != 0) {
		LOG_ERR("Failed to register endpoint");
		return err;
	}

	k_thread_create(&data->thread, config->stack, config->stack_size, udc_fx20_thread,
			(void *)dev, NULL, NULL,
			K_PRIO_COOP(CONFIG_UDC_INFINEON_FX20_THREAD_PRIORITY), K_ESSENTIAL,
			K_NO_WAIT);
	k_thread_name_set(&data->thread, dev->name);

	return 0;
}

static void udc_fx20_lock(const struct device *dev)
{
	udc_lock_internal(dev, K_FOREVER);
}

static void udc_fx20_unlock(const struct device *dev)
{
	udc_unlock_internal(dev);
}

static const struct udc_api udc_fx20_api = {
	.lock = udc_fx20_lock,
	.unlock = udc_fx20_unlock,
	.device_speed = udc_fx20_device_speed,
	.init = udc_fx20_init,
	.enable = udc_fx20_enable,
	.disable = udc_fx20_disable,
	.shutdown = udc_fx20_shutdown,
	.set_address = udc_fx20_set_address,
	.host_wakeup = udc_fx20_host_wakeup,
	.function_wake = fx20_ss_function_wake,
	.test_mode = udc_fx20_test_mode,
	.ss_link_policy = fx20_ss_link_policy,
	.ss_link_request = fx20_ss_link_request,
	.ep_enable = udc_fx20_ep_enable,
	.ep_disable = udc_fx20_ep_disable,
	.ep_set_halt = udc_fx20_ep_set_halt,
	.ep_clear_halt = udc_fx20_ep_clear_halt,
	.ep_enqueue = udc_fx20_ep_enqueue,
	.ep_dequeue = udc_fx20_ep_dequeue,
};

BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1, "The chip has one such controller");
BUILD_ASSERT(DT_INST_NUM_IRQS(0) == 1 + 2 * NUM_EPS + 5,
	     "The USB 2.0 interrupt, a DMA channel per endpoint and five of SuperSpeed");

/* Interrupt 0 is the USB 2.0 controller's, the DMA channels' follow */
#define DMA_IRQ(i, _)                                                                              \
	IRQ_CONNECT(DT_INST_IRQ_BY_IDX(0, UTIL_INC(i), irq),                                       \
		    DT_INST_IRQ_BY_IDX(0, UTIL_INC(i), priority), udc_fx20_dma_isr,                \
		    UINT_TO_POINTER(i), 0);                                                        \
	irq_enable(DT_INST_IRQ_BY_IDX(0, UTIL_INC(i), irq))

static void udc_fx20_irq_config(void)
{
	IRQ_CONNECT(DT_INST_IRQ_BY_IDX(0, 0, irq), DT_INST_IRQ_BY_IDX(0, 0, priority),
		    udc_fx20_usb_isr, DEVICE_DT_INST_GET(0), 0);
	LISTIFY(UTIL_X2(DT_INST_PROP(0, num_bidir_endpoints)), DMA_IRQ, (;));
}

K_KERNEL_STACK_DEFINE(udc_fx20_stack, CONFIG_UDC_INFINEON_FX20_STACK_SIZE);

static struct udc_ep_config ep_in[NUM_EPS];
static struct udc_ep_config ep_out[NUM_EPS];

static const struct udc_fx20_config udc_fx20_config = {
	.base = (MXS40USBHSDEV_Type *)DT_INST_REG_ADDR(0),
	.ep_in = ep_in,
	.ep_out = ep_out,
	.irq_config = udc_fx20_irq_config,
	.stack = udc_fx20_stack,
	.stack_size = K_KERNEL_STACK_SIZEOF(udc_fx20_stack),
	.vbus = GPIO_DT_SPEC_INST_GET_OR(0, vbus_gpios, {0}),
};

static struct udc_fx20_data udc_fx20_priv;

static struct udc_data udc_fx20_udc_data = {
	.mutex = Z_MUTEX_INITIALIZER(udc_fx20_udc_data.mutex),
	.priv = &udc_fx20_priv,
};

DEVICE_DT_INST_DEFINE(0, udc_fx20_preinit, NULL, &udc_fx20_udc_data, &udc_fx20_config, POST_KERNEL,
		      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &udc_fx20_api);
