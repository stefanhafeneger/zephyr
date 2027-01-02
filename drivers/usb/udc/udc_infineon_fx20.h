/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/* What the two halves of the EZ-USB FX20 device controller driver share */

#ifndef ZEPHYR_DRIVERS_USB_UDC_UDC_INFINEON_FX20_H_
#define ZEPHYR_DRIVERS_USB_UDC_UDC_INFINEON_FX20_H_

#include "udc_common.h"

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/kernel.h>
#include <soc.h>

#include <cy_device.h>
#include <cy_dma.h>

/* USBFXStack's headers rely on this order */
#include <cy_usb_common.h>
#include <cy_usbhs_cal_drv.h>
#include <cy_usbhs_dw_wrapper.h>
#ifdef CONFIG_UDC_INFINEON_FX20_SUPERSPEED
#include <cy_hbdma.h>
#include <cy_usbss_cal_drv.h>
#endif

#define NUM_EPS DT_INST_PROP(0, num_bidir_endpoints)
/*
 * DMA sockets in each direction: the endpoints', then at SuperSpeed those of
 * bulk streams 2 and up
 */
#ifdef CONFIG_UDC_INFINEON_FX20_SUPERSPEED
#define STREAM_SCKS (BIT(CONFIG_UDC_INFINEON_FX20_MAX_STREAMS) - 1U)
#else
#define STREAM_SCKS 0U
#endif
#define NUM_SCKS (NUM_EPS + STREAM_SCKS)

enum {
	DIR_OUT,
	DIR_IN,
};

/* Message types of our own, after those of the controller layers */
#define MSG_DMA    0x1000U /* a DataWire channel finished */
#define MSG_SS_DMA 0x1001U /* a high-bandwidth DMA socket finished */
#define MSG_SS_TRY 0x1002U /* time to try SuperSpeed again */
#define MSG_SENT   0x1003U /* the host has all of a USB 2.0 IN buffer */

struct fx20_msg {
	uint32_t type;
	uint32_t data[2];
};

/* Buffers an IN endpoint's DMA can hold at once at SuperSpeed */
#define FX20_RING 4U

struct fx20_ep {
	cy_stc_app_endp_dma_set_t dma;
	uint32_t len; /* bytes of the running transfer */
	bool direct;  /* SuperSpeed: the DMA works in the stack's buffer */
	bool zlp;     /* Hi-Speed IN: a zero-length packet is on its way */
	/* SuperSpeed bulk streams: a socket carrying one has its own state */
	uint8_t stream; /* 0 for none */
	uint8_t owner;  /* the endpoint's address */
	bool busy;
	bool pending; /* a short or zero length OUT packet waits for a transfer */
	uint16_t pending_size;
	uint8_t seq;      /* counts aborts, to drop late DMA interrupts */
	uint16_t retry;   /* SuperSpeed: blocks of the retry buffer, 0 for none */
	uint8_t retry_at; /* and the first of them */
	/* SuperSpeed IN: the first of the queue, which the DMA sends one after another */
	struct net_buf *ring[FX20_RING];
	uint8_t head;   /* the oldest of them */
	uint8_t queued; /* how many */
	bool running;   /* the socket is on, sending or waiting for more */
};

struct udc_fx20_config {
	MXS40USBHSDEV_Type *base;
	struct udc_ep_config *ep_in;
	struct udc_ep_config *ep_out;
	void (*irq_config)(void);
	k_thread_stack_t *stack;
	size_t stack_size;
	struct gpio_dt_spec vbus; /* optional: shows the host's power */
};

struct udc_fx20_data {
	cy_stc_usb_cal_ctxt_t cal;
#ifdef CONFIG_UDC_INFINEON_FX20_SUPERSPEED
	cy_stc_usbss_cal_ctxt_t ss;
	cy_stc_hbdma_context_t hbdma;
	uint64_t retry_used; /* blocks of the retry buffer in use */
	bool en_64k;         /* how the DMA counts in its descriptors */
	bool ss_connected;   /* the SuperSpeed terminations are on */
	uint8_t ss_fails;    /* SuperSpeed attempts in a row that failed */
	bool ss_retry;       /* try again at the next USB 2.0 bus reset */
	struct k_timer ss_timer;
	struct k_work link_work;
	uint8_t u1_policy;  /* enum udc_ss_link_policy */
	uint8_t u2_policy;
	uint8_t ss_link;    /* enum udc_ss_link_state, as last told to the stack */
	uint8_t link_seen;  /* the link's state, as the interrupt last saw it */
#endif
	struct fx20_ep ep[2][NUM_SCKS];
	atomic_t counting; /* USB 2.0 IN endpoints whose bytes are being counted off */
	struct k_thread thread;
	const struct device *dev;
	struct gpio_callback vbus_cb;
	struct k_work_delayable vbus_work;
	struct k_msgq msgq;
	char __aligned(4) msgq_buf[64 * sizeof(struct fx20_msg)];
	struct k_sem addr_sem;
	uint16_t ctrl_len; /* wLength of the current SETUP */
	bool hs_connected; /* the USB 2.0 pull-up is on */
	bool speed_hs;
	bool vbus;          /* the host's power, as last told to the stack */
	bool speed_ss;      /* the SuperSpeed link is the one in use */
	bool addr_pending;  /* status stage of SET_ADDRESS not yet seen */
#ifdef CONFIG_UDC_INFINEON_FX20_SUPERSPEED
	struct k_work_delayable lpm_work; /* lets U1 and U2 be accepted again */
	uint32_t lpm_traffic;             /* uptime when a transfer was last armed */
	bool lpm_held;                    /* U1 and U2 rejected while data moves */
#endif
};

static inline struct fx20_ep *fx20_ep_state(const struct device *dev, const uint8_t addr)
{
	struct udc_fx20_data *data = udc_get_private(dev);

	return &data->ep[USB_EP_DIR_IS_IN(addr) ? DIR_IN : DIR_OUT][USB_EP_GET_IDX(addr)];
}

/* The part of the chip's buffer RAM that is the driver's */
#define HBW_BASE DT_REG_ADDR(DT_INST_PHANDLE(0, memory_region))

/* In udc_infineon_fx20.c */

/* Report one transfer of an endpoint as done */
void fx20_buf_done(const struct device *dev, const struct udc_ep_config *const cfg,
		   struct net_buf *buf);

/* Called by both controller layers from their interrupt handlers */
bool fx20_cal_msg(void *ctx, void *arg);
void fx20_handle_setup(const struct device *dev, const uint32_t dat[2]);
void fx20_post_msg(struct udc_fx20_data *data, const struct fx20_msg *msg);
/* Take the queued transfer off an endpoint and report it */
void fx20_ep_complete(const struct device *dev, struct udc_ep_config *const cfg);
void fx20_hs_connect(const struct device *dev);
void fx20_hs_disconnect(const struct device *dev);

static inline bool is_iso(const struct udc_ep_config *const cfg)
{
	return (cfg->attributes & USB_EP_TRANSFER_TYPE_MASK) == USB_EP_TYPE_ISO;
}

static inline bool is_intr(const struct udc_ep_config *const cfg)
{
	return (cfg->attributes & USB_EP_TRANSFER_TYPE_MASK) == USB_EP_TYPE_INTERRUPT;
}

/* In udc_infineon_fx20_ss.c */

#ifdef CONFIG_UDC_INFINEON_FX20_SUPERSPEED

int fx20_ss_init(const struct device *dev);
/* Connect SuperSpeed, forgetting earlier failures */
void fx20_ss_start(const struct device *dev);
void fx20_ss_disconnect(const struct device *dev);
/* What the USB 2.0 half sees, to try SuperSpeed again after a failure */
void fx20_ss_usb2_setup(const struct device *dev);
void fx20_ss_usb2_reset(const struct device *dev);
/* A message the Hi-Speed half does not know */
void fx20_ss_msg(const struct device *dev, const struct fx20_msg *msg);
/* The data stage of a control transfer, its buffer queued on the endpoint */
void fx20_ss_ep0_start(const struct device *dev, const uint8_t addr);
void fx20_ss_ep0_ack(const struct device *dev);
void fx20_ss_ep_next(const struct device *dev, struct udc_ep_config *const cfg);
void fx20_ss_ep_stop(const struct device *dev, const uint8_t addr);
int fx20_ss_ep_enable(const struct device *dev, struct udc_ep_config *const cfg);
int fx20_ss_ep_disable(const struct device *dev, struct udc_ep_config *const cfg);
int fx20_ss_ep_halt(const struct device *dev, struct udc_ep_config *const cfg, const bool halt);
uint8_t fx20_ss_address(const struct device *dev);
int fx20_ss_link_policy(const struct device *dev, const enum udc_ss_link_policy u1,
			const enum udc_ss_link_policy u2);
int fx20_ss_link_request(const struct device *dev, const enum udc_ss_link_state state);
int fx20_ss_wakeup(const struct device *dev);
int fx20_ss_function_wake(const struct device *dev, const uint8_t iface);

#else /* never called: speed_ss stays false */

static inline int fx20_ss_init(const struct device *dev)
{
	return 0;
}

static inline void fx20_ss_start(const struct device *dev)
{
}

static inline void fx20_ss_usb2_setup(const struct device *dev)
{
}

static inline void fx20_ss_usb2_reset(const struct device *dev)
{
}

static inline void fx20_ss_disconnect(const struct device *dev)
{
}

static inline void fx20_ss_msg(const struct device *dev, const struct fx20_msg *msg)
{
}

static inline void fx20_ss_ep0_start(const struct device *dev, const uint8_t addr)
{
}

static inline void fx20_ss_ep0_ack(const struct device *dev)
{
}

static inline void fx20_ss_ep_next(const struct device *dev, struct udc_ep_config *const cfg)
{
}

static inline void fx20_ss_ep_stop(const struct device *dev, const uint8_t addr)
{
}

static inline int fx20_ss_ep_enable(const struct device *dev, struct udc_ep_config *const cfg)
{
	return 0;
}

static inline int fx20_ss_ep_disable(const struct device *dev, struct udc_ep_config *const cfg)
{
	return 0;
}

static inline int fx20_ss_ep_halt(const struct device *dev, struct udc_ep_config *const cfg,
				  const bool halt)
{
	return 0;
}

static inline int fx20_ss_link_policy(const struct device *dev, const enum udc_ss_link_policy u1,
				      const enum udc_ss_link_policy u2)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(u1);
	ARG_UNUSED(u2);

	return -ENOTSUP;
}

static inline int fx20_ss_link_request(const struct device *dev,
				       const enum udc_ss_link_state state)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(state);

	return -ENOTSUP;
}

static inline int fx20_ss_wakeup(const struct device *dev)
{
	ARG_UNUSED(dev);

	return -ENOTSUP;
}

static inline int fx20_ss_function_wake(const struct device *dev, const uint8_t iface)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(iface);

	return -ENOTSUP;
}

static inline uint8_t fx20_ss_address(const struct device *dev)
{
	return 0U;
}

#endif /* CONFIG_UDC_INFINEON_FX20_SUPERSPEED */

#endif /* ZEPHYR_DRIVERS_USB_UDC_UDC_INFINEON_FX20_H_ */
