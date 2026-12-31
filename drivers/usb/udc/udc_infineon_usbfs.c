/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * USB device controller driver for Infineon's full-speed USB block (MXUSBFS),
 * on top of the peripheral driver library's USBFS device driver. Data is
 * copied by the CPU through the block's 512-byte endpoint buffer.
 *
 * The block has no suspend interrupt and no VBUS detection; neither is
 * reported.
 */

#define DT_DRV_COMPAT infineon_usbfs

#include "udc_common.h"

#include <zephyr/drivers/usb/udc.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include <cy_usbfs_dev_drv.h>

LOG_MODULE_REGISTER(udc_infineon_usbfs, CONFIG_UDC_DRIVER_LOG_LEVEL);

#define EP0_MPS CY_USBFS_DEV_DRV_EP0_BUFFER_SIZE /* 8 bytes */
#define EPX_MPS 64U
#define NUM_EPX 8U /* data endpoints 1 to 8 */

/*
 * Each data endpoint works in one direction only. This split suits two CDC ACM
 * functions, which want two IN endpoints and one OUT endpoint each.
 */
#define EPX_IN_MASK (BIT(1) | BIT(2) | BIT(4) | BIT(5) | BIT(7))

/* What the interrupt handler leaves for the thread to do */
enum {
	EVT_RESET,
	EVT_SETUP,
	EVT_EP0_OUT,
	EVT_EP0_IN,
	EVT_EP_DONE,                     /* one bit per data endpoint */
	EVT_EP_ERR = EVT_EP_DONE + NUM_EPX, /* likewise */
};

struct udc_ifx_usbfs_config {
	USBFS_Type *base;
	struct udc_ep_config *ep_in;
	struct udc_ep_config *ep_out;
	void (*irq_config)(void);
	k_thread_stack_t *stack;
	size_t stack_size;
};

struct udc_ifx_usbfs_data {
	cy_stc_usbfs_dev_drv_context_t pdl;
	const struct device *dev;
	struct k_thread thread;
	struct k_sem sem;
	atomic_t events;
	uint8_t setup[8];                /* written by the interrupt handler */
	uint8_t ep0_packet[EP0_MPS];     /* OUT data stage */
	uint8_t packet[EPX_MPS];         /* OUT data endpoints */
	uint16_t ctrl_out_len;           /* wLength of the current SETUP */
	uint16_t in_len[NUM_EPX + 1];    /* bytes loaded into an IN endpoint */
	uint16_t allocated;              /* endpoints that have buffer space */
};

static void post_event(struct udc_ifx_usbfs_data *data, const unsigned int event)
{
	atomic_set_bit(&data->events, event);
	k_sem_give(&data->sem);
}

static void bus_reset_cb(USBFS_Type *base, cy_stc_usbfs_dev_drv_context_t *context)
{
	struct udc_ifx_usbfs_data *data = CONTAINER_OF(context, struct udc_ifx_usbfs_data, pdl);

	ARG_UNUSED(base);
	atomic_clear(&data->events);
	post_event(data, EVT_RESET);
}

static void setup_cb(USBFS_Type *base, cy_stc_usbfs_dev_drv_context_t *context)
{
	struct udc_ifx_usbfs_data *data = CONTAINER_OF(context, struct udc_ifx_usbfs_data, pdl);

	Cy_USBFS_Dev_Drv_Ep0GetSetup(base, data->setup, context);
	/* The previous control transfer is over */
	atomic_clear_bit(&data->events, EVT_EP0_OUT);
	atomic_clear_bit(&data->events, EVT_EP0_IN);
	post_event(data, EVT_SETUP);
}

static void ep0_in_cb(USBFS_Type *base, cy_stc_usbfs_dev_drv_context_t *context)
{
	ARG_UNUSED(base);
	post_event(CONTAINER_OF(context, struct udc_ifx_usbfs_data, pdl), EVT_EP0_IN);
}

static void ep0_out_cb(USBFS_Type *base, cy_stc_usbfs_dev_drv_context_t *context)
{
	ARG_UNUSED(base);
	post_event(CONTAINER_OF(context, struct udc_ifx_usbfs_data, pdl), EVT_EP0_OUT);
}

static void ep_cb(USBFS_Type *base, uint32_t addr, uint32_t error,
		  cy_stc_usbfs_dev_drv_context_t *context)
{
	struct udc_ifx_usbfs_data *data = CONTAINER_OF(context, struct udc_ifx_usbfs_data, pdl);
	const unsigned int idx = USB_EP_GET_IDX(addr) - 1U;

	ARG_UNUSED(base);
	post_event(data, (error != 0U ? EVT_EP_ERR : EVT_EP_DONE) + idx);
}

static void udc_ifx_usbfs_isr(const struct device *dev)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);

	Cy_USBFS_Dev_Drv_Interrupt(config->base,
				   Cy_USBFS_Dev_Drv_GetInterruptCauseHi(config->base),
				   &data->pdl);
}

/*
 * Endpoint 0. A new SETUP packet ends the transfer before it, so the registers
 * are only touched with interrupts locked and no SETUP waiting.
 */

/* Send the next packet of the data stage queued on EP0 IN */
static void ep0_in(const struct device *dev)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, USB_CONTROL_EP_IN);
	struct net_buf *buf = udc_buf_peek(cfg);
	bool last = false;
	unsigned int key;

	if (buf == NULL) {
		return;
	}

	key = irq_lock();
	if (!atomic_test_bit(&data->events, EVT_SETUP)) {
		const size_t len = MIN(buf->len, EP0_MPS);

		(void)Cy_USBFS_Dev_Drv_Ep0Write(config->base, buf->data, len, &data->pdl);
		net_buf_pull(buf, len);
		if (buf->len == 0U) {
			if (len == EP0_MPS && udc_ep_buf_has_zlp(buf)) {
				udc_ep_buf_clear_zlp(buf);
			} else {
				/* Last packet: the block then takes the status stage */
				Cy_USBFS_Dev_Drv_Ep0Read(config->base, NULL, 0U, &data->pdl);
				last = true;
			}
		}
	}
	irq_unlock(key);

	if (last) {
		udc_submit_ep_event(dev, udc_buf_get(cfg), 0);
	}
}

/* Get ready for the next packet of an OUT data stage */
static void ep0_out_arm(const struct device *dev)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);
	const unsigned int key = irq_lock();

	if (!atomic_test_bit(&data->events, EVT_SETUP)) {
		Cy_USBFS_Dev_Drv_Ep0Read(config->base, data->ep0_packet, EP0_MPS, &data->pdl);
	}
	irq_unlock(key);
}

static void ep0_out(const struct device *dev)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, USB_CONTROL_EP_OUT);
	struct net_buf *buf = udc_buf_peek(cfg);
	unsigned int key;
	uint32_t len = 0U;

	if (buf == NULL || !udc_get_buf_info(buf)->data) {
		/* The status stage of a read: the host may cut the data short */
		buf = udc_buf_get(udc_get_ep_cfg(dev, USB_CONTROL_EP_IN));
		if (buf != NULL) {
			udc_submit_ep_event(dev, buf, 0);
		}
		return;
	}

	key = irq_lock();
	if (!atomic_test_bit(&data->events, EVT_SETUP)) {
		len = Cy_USBFS_Dev_Drv_Ep0ReadResult(config->base, &data->pdl);
	}
	irq_unlock(key);

	net_buf_add_mem(buf, data->ep0_packet, MIN(len, net_buf_tailroom(buf)));
	if (len == EP0_MPS && buf->len < data->ctrl_out_len && net_buf_tailroom(buf) > 0U) {
		ep0_out_arm(dev);
		return;
	}

	udc_submit_ep_event(dev, udc_buf_get(cfg), 0);
}

/* Answer the status stage of a control transfer without an IN data stage */
static int ep0_status_in(const struct device *dev, struct udc_ep_config *const cfg,
			 struct net_buf *const buf)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);
	bool armed = false;
	const unsigned int key = irq_lock();

	if (!atomic_test_bit(&data->events, EVT_SETUP)) {
		(void)Cy_USBFS_Dev_Drv_Ep0Write(config->base, NULL, 0U, &data->pdl);
		armed = true;
	}
	irq_unlock(key);

	if (!armed) {
		/* udc_setup_received() cancels it */
		udc_buf_put(cfg, buf);
		return 0;
	}

	return udc_submit_ep_event(dev, buf, 0);
}

static void handle_setup(const struct device *dev)
{
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);
	uint8_t setup[8];
	const unsigned int key = irq_lock();

	memcpy(setup, data->setup, sizeof(setup));
	irq_unlock(key);

	data->ctrl_out_len = sys_get_le16(&setup[6]);
	udc_setup_received(dev, setup);
}

/* Data endpoints */

static struct udc_ep_config *epx_cfg(const struct device *dev, const unsigned int idx)
{
	return udc_get_ep_cfg(dev, (EPX_IN_MASK & BIT(idx)) != 0U ? USB_EP_DIR_IN | idx : idx);
}

/* Start the next queued transfer, if the endpoint is free */
static void ep_next(const struct device *dev, struct udc_ep_config *const cfg)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);
	const unsigned int idx = USB_EP_GET_IDX(cfg->addr);
	struct net_buf *buf;

	if (udc_ep_is_busy(cfg) || cfg->stat.halted) {
		return;
	}

	buf = udc_buf_peek(cfg);
	if (buf == NULL) {
		return;
	}

	udc_ep_set_busy(cfg, true);
	if (USB_EP_DIR_IS_IN(cfg->addr)) {
		data->in_len[idx] = MIN(buf->len, cfg->mps);
		if (data->in_len[idx] == 0U) {
			udc_ep_buf_clear_zlp(buf);
		}
		(void)Cy_USBFS_Dev_Drv_LoadInEndpoint(config->base, idx, buf->data,
						      data->in_len[idx], &data->pdl);
	} else {
		Cy_USBFS_Dev_Drv_EnableOutEndpoint(config->base, idx, &data->pdl);
	}
}

static void ep_done(const struct device *dev, const unsigned int idx, const bool error)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);
	struct udc_ep_config *cfg = epx_cfg(dev, idx);
	struct net_buf *buf = udc_buf_peek(cfg);

	if (buf == NULL || !udc_ep_is_busy(cfg)) {
		return;
	}

	if (USB_EP_DIR_IS_IN(cfg->addr)) {
		net_buf_pull(buf, data->in_len[idx]);
		if (buf->len > 0U || udc_ep_buf_has_zlp(buf)) {
			udc_ep_set_busy(cfg, false);
			ep_next(dev, cfg);
			return;
		}
	} else {
		uint32_t len = 0U;

		if (error) {
			/* A repeated packet: drop it and wait for the next one */
			Cy_USBFS_Dev_Drv_EnableOutEndpoint(config->base, idx, &data->pdl);
			return;
		}

		(void)Cy_USBFS_Dev_Drv_ReadOutEndpoint(config->base, idx, data->packet,
						       sizeof(data->packet), &len, &data->pdl);
		net_buf_add_mem(buf, data->packet, MIN(len, net_buf_tailroom(buf)));
		if (len == cfg->mps && net_buf_tailroom(buf) > 0U) {
			Cy_USBFS_Dev_Drv_EnableOutEndpoint(config->base, idx, &data->pdl);
			return;
		}
	}

	buf = udc_buf_get(cfg);
	udc_ep_set_busy(cfg, false);
	udc_submit_ep_event(dev, buf, 0);
	ep_next(dev, cfg);
}

static void udc_ifx_usbfs_thread(void *p1, void *p2, void *p3)
{
	const struct device *dev = p1;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		k_sem_take(&data->sem, K_FOREVER);
		udc_lock_internal(dev, K_FOREVER);

		if (atomic_test_and_clear_bit(&data->events, EVT_RESET)) {
			data->allocated = 0U;
			udc_submit_event(dev, UDC_EVT_RESET, 0);
		}
		if (atomic_test_and_clear_bit(&data->events, EVT_SETUP)) {
			handle_setup(dev);
		}
		if (atomic_test_and_clear_bit(&data->events, EVT_EP0_OUT)) {
			ep0_out(dev);
		}
		if (atomic_test_and_clear_bit(&data->events, EVT_EP0_IN)) {
			ep0_in(dev);
		}
		for (unsigned int i = 0; i < NUM_EPX; i++) {
			if (atomic_test_and_clear_bit(&data->events, EVT_EP_ERR + i)) {
				ep_done(dev, i + 1U, true);
			}
			if (atomic_test_and_clear_bit(&data->events, EVT_EP_DONE + i)) {
				ep_done(dev, i + 1U, false);
			}
		}

		udc_unlock_internal(dev);
	}
}

static int udc_ifx_usbfs_ep_enqueue(const struct device *dev, struct udc_ep_config *const cfg,
				    struct net_buf *buf)
{
	const struct udc_buf_info *bi = udc_get_buf_info(buf);

	if (cfg->addr == USB_CONTROL_EP_IN && bi->status) {
		return ep0_status_in(dev, cfg, buf);
	}

	udc_buf_put(cfg, buf);

	if (USB_EP_GET_IDX(cfg->addr) == 0U) {
		if (bi->data && cfg->addr == USB_CONTROL_EP_IN) {
			ep0_in(dev);
		} else if (bi->data) {
			ep0_out_arm(dev);
		}
		return 0;
	}

	ep_next(dev, cfg);

	return 0;
}

static int udc_ifx_usbfs_ep_dequeue(const struct device *dev, struct udc_ep_config *const cfg)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);
	const unsigned int idx = USB_EP_GET_IDX(cfg->addr);

	if (idx != 0U) {
		/* Fails for an endpoint that is not enabled: nothing to abort then */
		(void)Cy_USBFS_Dev_Drv_Abort(config->base, idx, &data->pdl);
		atomic_clear_bit(&data->events, EVT_EP_DONE + idx - 1U);
		atomic_clear_bit(&data->events, EVT_EP_ERR + idx - 1U);
	}

	udc_ep_cancel_queued(dev, cfg);
	udc_ep_set_busy(cfg, false);

	return 0;
}

static int udc_ifx_usbfs_ep_enable(const struct device *dev, struct udc_ep_config *const cfg)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);
	const unsigned int idx = USB_EP_GET_IDX(cfg->addr);
	cy_stc_usb_dev_ep_config_t ep = {
		.enableEndpoint = true,
		.maxPacketSize = cfg->mps,
		.bufferSize = EPX_MPS,
		.endpointAddr = cfg->addr,
		.attributes = cfg->attributes,
	};

	if (idx == 0U) {
		return 0;
	}

	/* Buffer space is handed out once per bus reset and then kept */
	ep.allocBuffer = (data->allocated & BIT(idx)) == 0U;
	if (Cy_USBFS_Dev_Drv_AddEndpoint(config->base, &ep, &data->pdl) !=
	    CY_USBFS_DEV_DRV_SUCCESS) {
		LOG_ERR("Failed to enable ep 0x%02x", cfg->addr);
		return -EIO;
	}
	data->allocated |= BIT(idx);
	Cy_USBFS_Dev_Drv_RegisterEndpointCallback(config->base, idx, ep_cb, &data->pdl);

	return 0;
}

static int udc_ifx_usbfs_ep_disable(const struct device *dev, struct udc_ep_config *const cfg)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);

	if (USB_EP_GET_IDX(cfg->addr) == 0U) {
		return 0;
	}

	if (Cy_USBFS_Dev_Drv_RemoveEndpoint(config->base, cfg->addr, &data->pdl) !=
	    CY_USBFS_DEV_DRV_SUCCESS) {
		return -EIO;
	}

	return 0;
}

static int udc_ifx_usbfs_ep_set_halt(const struct device *dev, struct udc_ep_config *const cfg)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);
	const unsigned int idx = USB_EP_GET_IDX(cfg->addr);

	if (idx == 0U) {
		/* The next SETUP packet ends the stall */
		Cy_USBFS_Dev_Drv_Ep0Stall(config->base);
		return 0;
	}

	if (Cy_USBFS_Dev_Drv_StallEndpoint(config->base, idx, &data->pdl) !=
	    CY_USBFS_DEV_DRV_SUCCESS) {
		return -EIO;
	}
	cfg->stat.halted = true;

	return 0;
}

static int udc_ifx_usbfs_ep_clear_halt(const struct device *dev, struct udc_ep_config *const cfg)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);
	const unsigned int idx = USB_EP_GET_IDX(cfg->addr);

	if (idx == 0U) {
		return 0;
	}

	if (Cy_USBFS_Dev_Drv_UnStallEndpoint(config->base, idx, &data->pdl) !=
	    CY_USBFS_DEV_DRV_SUCCESS) {
		return -EIO;
	}
	cfg->stat.halted = false;
	ep_next(dev, cfg);

	return 0;
}

static int udc_ifx_usbfs_set_address(const struct device *dev, const uint8_t addr)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);

	if (addr == 0U) {
		Cy_USBFS_Dev_Drv_SetDeviceAddress(config->base, 0U);
	} else {
		/* Takes effect after the status stage */
		Cy_USBFS_Dev_Drv_SetAddress(config->base, addr, &data->pdl);
	}

	return 0;
}

static int udc_ifx_usbfs_host_wakeup(const struct device *dev)
{
	ARG_UNUSED(dev);

	return -ENOTSUP;
}

static enum udc_bus_speed udc_ifx_usbfs_device_speed(const struct device *dev)
{
	ARG_UNUSED(dev);

	return UDC_BUS_SPEED_FS;
}

static int udc_ifx_usbfs_enable(const struct device *dev)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);

	Cy_USBFS_Dev_Drv_Enable(config->base, &data->pdl);

	return 0;
}

static int udc_ifx_usbfs_disable(const struct device *dev)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);

	Cy_USBFS_Dev_Drv_Disable(config->base, &data->pdl);

	return 0;
}

static int udc_ifx_usbfs_init(const struct device *dev)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);
	const cy_stc_usbfs_dev_drv_config_t pdl_config = {
		.mode = CY_USBFS_DEV_DRV_EP_MANAGEMENT_CPU,
		.intrLevelSel = 0U, /* every source on the high-level interrupt */
		.epAccess = CY_USBFS_DEV_DRV_USE_8_BITS_DR,
	};

	if (Cy_USBFS_Dev_Drv_Init(config->base, &pdl_config, &data->pdl) !=
	    CY_USBFS_DEV_DRV_SUCCESS) {
		return -EIO;
	}

	Cy_USBFS_Dev_Drv_RegisterServiceCallback(config->base, CY_USB_DEV_BUS_RESET,
						 bus_reset_cb, &data->pdl);
	Cy_USBFS_Dev_Drv_RegisterServiceCallback(config->base, CY_USB_DEV_EP0_SETUP,
						 setup_cb, &data->pdl);
	Cy_USBFS_Dev_Drv_RegisterServiceCallback(config->base, CY_USB_DEV_EP0_IN,
						 ep0_in_cb, &data->pdl);
	Cy_USBFS_Dev_Drv_RegisterServiceCallback(config->base, CY_USB_DEV_EP0_OUT,
						 ep0_out_cb, &data->pdl);

	if (udc_ep_enable_internal(dev, USB_CONTROL_EP_OUT, USB_EP_TYPE_CONTROL, EP0_MPS, 0) ||
	    udc_ep_enable_internal(dev, USB_CONTROL_EP_IN, USB_EP_TYPE_CONTROL, EP0_MPS, 0)) {
		LOG_ERR("Failed to enable the control endpoint");
		return -EIO;
	}

	config->irq_config();

	return 0;
}

static int udc_ifx_usbfs_shutdown(const struct device *dev)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);

	irq_disable(DT_INST_IRQN(0));

	if (udc_ep_disable_internal(dev, USB_CONTROL_EP_OUT) ||
	    udc_ep_disable_internal(dev, USB_CONTROL_EP_IN)) {
		LOG_ERR("Failed to disable the control endpoint");
		return -EIO;
	}

	Cy_USBFS_Dev_Drv_DeInit(config->base, &data->pdl);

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
		cfg->caps.mps = EPX_MPS;
	}

	return udc_register_ep(dev, cfg);
}

static int udc_ifx_usbfs_preinit(const struct device *dev)
{
	const struct udc_ifx_usbfs_config *config = dev->config;
	struct udc_ifx_usbfs_data *data = udc_get_private(dev);
	struct udc_data *udc = dev->data;
	int err;

	data->dev = dev;
	k_mutex_init(&udc->mutex);
	k_sem_init(&data->sem, 0, 1);

	udc->caps.mps0 = UDC_MPS0_8;
	udc->caps.out_ack = true;
	udc->caps.addr_before_status = true;

	err = register_ep(dev, &config->ep_out[0], USB_CONTROL_EP_OUT);
	if (err == 0) {
		err = register_ep(dev, &config->ep_in[0], USB_CONTROL_EP_IN);
	}
	for (unsigned int i = 1; i <= NUM_EPX && err == 0; i++) {
		if ((EPX_IN_MASK & BIT(i)) != 0U) {
			err = register_ep(dev, &config->ep_in[i], USB_EP_DIR_IN | i);
		} else {
			err = register_ep(dev, &config->ep_out[i], i);
		}
	}
	if (err != 0) {
		LOG_ERR("Failed to register endpoint");
		return err;
	}

	k_thread_create(&data->thread, config->stack, config->stack_size, udc_ifx_usbfs_thread,
			(void *)dev, NULL, NULL,
			K_PRIO_COOP(CONFIG_UDC_INFINEON_USBFS_THREAD_PRIORITY), K_ESSENTIAL,
			K_NO_WAIT);
	k_thread_name_set(&data->thread, dev->name);

	return 0;
}

static void udc_ifx_usbfs_lock(const struct device *dev)
{
	udc_lock_internal(dev, K_FOREVER);
}

static void udc_ifx_usbfs_unlock(const struct device *dev)
{
	udc_unlock_internal(dev);
}

static const struct udc_api udc_ifx_usbfs_api = {
	.lock = udc_ifx_usbfs_lock,
	.unlock = udc_ifx_usbfs_unlock,
	.device_speed = udc_ifx_usbfs_device_speed,
	.init = udc_ifx_usbfs_init,
	.enable = udc_ifx_usbfs_enable,
	.disable = udc_ifx_usbfs_disable,
	.shutdown = udc_ifx_usbfs_shutdown,
	.set_address = udc_ifx_usbfs_set_address,
	.host_wakeup = udc_ifx_usbfs_host_wakeup,
	.ep_enable = udc_ifx_usbfs_ep_enable,
	.ep_disable = udc_ifx_usbfs_ep_disable,
	.ep_set_halt = udc_ifx_usbfs_ep_set_halt,
	.ep_clear_halt = udc_ifx_usbfs_ep_clear_halt,
	.ep_enqueue = udc_ifx_usbfs_ep_enqueue,
	.ep_dequeue = udc_ifx_usbfs_ep_dequeue,
};

#define UDC_IFX_USBFS_DEFINE(n)                                                                    \
	K_KERNEL_STACK_DEFINE(udc_ifx_usbfs_stack_##n, CONFIG_UDC_INFINEON_USBFS_STACK_SIZE);      \
                                                                                                   \
	static struct udc_ep_config ep_in_##n[NUM_EPX + 1];                                        \
	static struct udc_ep_config ep_out_##n[NUM_EPX + 1];                                       \
                                                                                                   \
	static void irq_config_##n(void)                                                           \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), udc_ifx_usbfs_isr,          \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
                                                                                                   \
	static const struct udc_ifx_usbfs_config udc_ifx_usbfs_config_##n = {                      \
		.base = (USBFS_Type *)DT_INST_REG_ADDR(n),                                         \
		.ep_in = ep_in_##n,                                                                \
		.ep_out = ep_out_##n,                                                              \
		.irq_config = irq_config_##n,                                                      \
		.stack = udc_ifx_usbfs_stack_##n,                                                  \
		.stack_size = K_KERNEL_STACK_SIZEOF(udc_ifx_usbfs_stack_##n),                      \
	};                                                                                         \
                                                                                                   \
	static struct udc_ifx_usbfs_data udc_ifx_usbfs_priv_##n;                                   \
                                                                                                   \
	static struct udc_data udc_data_##n = {                                                    \
		.mutex = Z_MUTEX_INITIALIZER(udc_data_##n.mutex),                                  \
		.priv = &udc_ifx_usbfs_priv_##n,                                                   \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, udc_ifx_usbfs_preinit, NULL, &udc_data_##n,                       \
			      &udc_ifx_usbfs_config_##n, POST_KERNEL,                              \
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &udc_ifx_usbfs_api);

/* The chip has one such block */
DT_INST_FOREACH_STATUS_OKAY(UDC_IFX_USBFS_DEFINE)
