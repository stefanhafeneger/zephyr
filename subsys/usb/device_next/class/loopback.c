/*
 * Copyright (c) 2022, 2025 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/usb/usbd.h>
#include <zephyr/sys/util.h>
#include <zephyr/shell/shell.h>
#include <zephyr/drivers/usb/udc.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(usb_loopback, CONFIG_USBD_LOOPBACK_LOG_LEVEL);

/*
 * This function does not define its own pool and requires a large enough UDC
 * pool. To use it with the Linux kernel tool testusb, we need about 4096 bytes
 * in the current configuration.
 */

/*
 * NOTE: this class is experimental and is in development.
 * Primary purpose currently is testing of the class initialization and
 * interface and endpoint configuration.
 */

#define LB_VENDOR_REQ_OUT		0x5b
#define LB_VENDOR_REQ_IN		0x5c
#define LB_VENDOR_REQ_STREAMS		0x5d

#define LB_FS_INT_EP_MPS		USB_TPL_TO_MPS(64)

#define LB_HS_INT_IN_EP_TPL							\
	USB_TPL_ROUND_UP(CONFIG_USBD_LOOPBACK_HS_INT_IN_EP_TPL)
#define LB_HS_INT_IN_EP_MPS		USB_TPL_TO_MPS(LB_HS_INT_IN_EP_TPL)
#define LB_HS_INT_IN_EP_INTERVAL						\
	(USB_MPS_ADDITIONAL_TRANSACTIONS(LB_HS_INT_IN_EP_MPS) != 0 ? 125 : 1000)

#define LB_HS_INT_OUT_EP_TPL							\
	USB_TPL_ROUND_UP(CONFIG_USBD_LOOPBACK_HS_INT_OUT_EP_TPL)
#define LB_HS_INT_OUT_EP_MPS		USB_TPL_TO_MPS(LB_HS_INT_OUT_EP_TPL)
#define LB_HS_INT_OUT_EP_INTERVAL						\
	(USB_MPS_ADDITIONAL_TRANSACTIONS(LB_HS_INT_OUT_EP_MPS) != 0 ? 125 : 1000)

#define LB_FS_ISO_EP_MPS		USB_TPL_TO_MPS(256)

#define LB_HS_ISO_IN_EP_TPL							\
	USB_TPL_ROUND_UP(CONFIG_USBD_LOOPBACK_HS_ISO_IN_EP_TPL)
#define LB_HS_ISO_IN_EP_MPS		USB_TPL_TO_MPS(LB_HS_ISO_IN_EP_TPL)
#define LB_HS_ISO_IN_EP_INTERVAL						\
	(USB_MPS_ADDITIONAL_TRANSACTIONS(LB_HS_ISO_IN_EP_MPS) != 0 ? 125 : 500)

#define LB_HS_ISO_OUT_EP_TPL							\
	USB_TPL_ROUND_UP(CONFIG_USBD_LOOPBACK_HS_ISO_OUT_EP_TPL)
#define LB_HS_ISO_OUT_EP_MPS		USB_TPL_TO_MPS(LB_HS_ISO_OUT_EP_TPL)
#define LB_HS_ISO_OUT_EP_INTERVAL						\
	(USB_MPS_ADDITIONAL_TRANSACTIONS(LB_HS_ISO_OUT_EP_MPS) != 0 ? 125 : 500)

/*
 * At SuperSpeed a periodic endpoint sends its bytes per interval in packets
 * of up to 1024 bytes, in a burst; an isochronous endpoint in up to 16
 * packets per burst and up to 3 bursts (Mult). Interrupt endpoints use the
 * high speed TPL.
 */
#define LB_SS_EP_MPS(tpl)		MIN((tpl), 1024U)
#define LB_SS_EP_BURST(tpl, mult)	(DIV_ROUND_UP((tpl), 1024U * (mult)) - 1U)

#define LB_SS_BULK_EP_BURST		(CONFIG_USBD_LOOPBACK_SS_BULK_BURST - 1U)

/*
 * SuperSpeed bulk streams: the host's data on stream n of the OUT endpoint
 * goes back on stream n of the IN endpoint (stream IDs 1 to 2^MaxStreams).
 *
 * Which streams are in use is agreed by the device class (USB 3.2 4.4.6.4),
 * and a device may only start the streams the host has made active
 * (8.12.1.4.3.4); a host may set up fewer than the device declares. Here the
 * host says so with the vendor request LB_VENDOR_REQ_STREAMS (no data stage,
 * wValue the highest stream ID it uses), and only streams 1 to wValue get an
 * OUT transfer queued.
 */
#define LB_SS_BULK_STREAMS		CONFIG_USBD_LOOPBACK_SS_BULK_STREAMS
#define LB_SS_STREAM_SIZE		(1024U * CONFIG_USBD_LOOPBACK_SS_BULK_BURST)

#define LB_SS_ISO_MULT			CONFIG_USBD_LOOPBACK_SS_ISO_MULT
#define LB_SS_ISO_IN_EP_TPL		CONFIG_USBD_LOOPBACK_SS_ISO_IN_EP_TPL
#define LB_SS_ISO_OUT_EP_TPL		CONFIG_USBD_LOOPBACK_SS_ISO_OUT_EP_TPL
#define LB_SS_ISO_EP_INTERVAL(tpl)	((tpl) > 1024U ? 125 : 500)

BUILD_ASSERT(LB_SS_ISO_MULT == 1U || (LB_SS_EP_BURST(LB_SS_ISO_IN_EP_TPL, LB_SS_ISO_MULT) > 0U &&
				      LB_SS_EP_BURST(LB_SS_ISO_OUT_EP_TPL, LB_SS_ISO_MULT) > 0U),
	     "SuperSpeed isochronous Mult needs a burst of more than one packet");
BUILD_ASSERT(LB_SS_EP_BURST(LB_SS_ISO_IN_EP_TPL, LB_SS_ISO_MULT) < 16U &&
	     LB_SS_EP_BURST(LB_SS_ISO_OUT_EP_TPL, LB_SS_ISO_MULT) < 16U,
	     "SuperSpeed isochronous TPL needs a burst of more than 16 packets");

#define LB_HS_INT_EP_TPL_MAX		MAX(LB_HS_INT_IN_EP_TPL, LB_HS_INT_OUT_EP_TPL)
#define LB_HS_ISO_EP_TPL_MAX		MAX(LB_HS_ISO_IN_EP_TPL, LB_HS_ISO_OUT_EP_TPL)
/* Without SuperSpeed the SuperSpeed TPLs keep their high speed defaults */
#define LB_SS_EP_TPL_MAX		MAX(LB_SS_ISO_IN_EP_TPL, LB_SS_ISO_OUT_EP_TPL)
/* Internal buffer for intermediate test data */
static uint8_t lb_buf[MAX(MAX(MAX(LB_HS_INT_EP_TPL_MAX, LB_HS_ISO_EP_TPL_MAX), LB_SS_EP_TPL_MAX),
			  1024)];

#define LB_FUNCTION_ENABLED		0
#define LB_FUNCTION_BULK_MANUAL		1
#define LB_FUNCTION_IN_ENGAGED		2
#define LB_FUNCTION_OUT_ENGAGED		3
#define LB_FUNCTION_INT_IN_ENGAGED	4
#define LB_FUNCTION_INT_OUT_ENGAGED	5
#define LB_FUNCTION_ISO_IN_1_ENGAGED	6
#define LB_FUNCTION_ISO_OUT_1_ENGAGED	7
#define LB_FUNCTION_ISO_IN_2_ENGAGED	8
#define LB_FUNCTION_ISO_OUT_2_ENGAGED	9

/* Make supported vendor request visible for the device stack */
static const struct usbd_cctx_vendor_req lb_vregs =
	USBD_VENDOR_REQ(LB_VENDOR_REQ_OUT, LB_VENDOR_REQ_IN, LB_VENDOR_REQ_STREAMS);

struct loopback_desc {
	struct usb_if_descriptor if0;
	struct usb_if_descriptor if0_1;
	struct usb_ep_descriptor if0_1_out_ep;
	struct usb_ep_descriptor if0_1_in_ep;
	struct usb_ep_descriptor if0_1_hs_out_ep;
	struct usb_ep_descriptor if0_1_hs_in_ep;
	struct usb_ep_descriptor if0_1_int_out_ep;
	struct usb_ep_descriptor if0_1_int_in_ep;
	struct usb_ep_descriptor if0_1_hs_int_out_ep;
	struct usb_ep_descriptor if0_1_hs_int_in_ep;
	struct usb_ep_descriptor if0_1_iso_in_ep;
	struct usb_ep_descriptor if0_1_iso_out_ep;
	struct usb_ep_descriptor if0_1_hs_iso_in_ep;
	struct usb_ep_descriptor if0_1_hs_iso_out_ep;
	struct usb_ep_descriptor if0_1_ss_out_ep;
	struct usb_ss_ep_companion_descriptor if0_1_ss_out_comp;
	struct usb_ep_descriptor if0_1_ss_in_ep;
	struct usb_ss_ep_companion_descriptor if0_1_ss_in_comp;
	struct usb_ep_descriptor if0_1_ss_int_out_ep;
	struct usb_ss_ep_companion_descriptor if0_1_ss_int_out_comp;
	struct usb_ep_descriptor if0_1_ss_int_in_ep;
	struct usb_ss_ep_companion_descriptor if0_1_ss_int_in_comp;
	struct usb_ep_descriptor if0_1_ss_iso_in_ep;
	struct usb_ss_ep_companion_descriptor if0_1_ss_iso_in_comp;
	struct usb_ep_descriptor if0_1_ss_iso_out_ep;
	struct usb_ss_ep_companion_descriptor if0_1_ss_iso_out_comp;
	struct usb_desc_header nil_desc;
};

struct lb_data {
	struct loopback_desc *const desc;
	const struct usb_desc_header *const *const fs_desc;
	const struct usb_desc_header *const *const hs_desc;
	const struct usb_desc_header *const *const ss_desc;
	atomic_t state;
	/* Highest active stream ID, 0 until the host has sent it */
	uint16_t streams;
};

static uint8_t lb_get_bulk_out(struct usbd_class_data *const c_data)
{
	struct lb_data *data = usbd_class_get_private(c_data);
	struct usbd_context *uds_ctx = usbd_class_get_ctx(c_data);
	struct loopback_desc *desc = data->desc;

	if (USBD_SUPPORTS_SUPER_SPEED && usbd_bus_speed(uds_ctx) == USBD_SPEED_SS) {
		return desc->if0_1_ss_out_ep.bEndpointAddress;
	}

	if (usbd_bus_speed(uds_ctx) == USBD_SPEED_HS) {
		return desc->if0_1_hs_out_ep.bEndpointAddress;
	}

	return desc->if0_1_out_ep.bEndpointAddress;
}

static uint8_t lb_get_bulk_in(struct usbd_class_data *const c_data)
{
	struct lb_data *data = usbd_class_get_private(c_data);
	struct usbd_context *uds_ctx = usbd_class_get_ctx(c_data);
	struct loopback_desc *desc = data->desc;

	if (USBD_SUPPORTS_SUPER_SPEED && usbd_bus_speed(uds_ctx) == USBD_SPEED_SS) {
		return desc->if0_1_ss_in_ep.bEndpointAddress;
	}

	if (usbd_bus_speed(uds_ctx) == USBD_SPEED_HS) {
		return desc->if0_1_hs_in_ep.bEndpointAddress;
	}

	return desc->if0_1_in_ep.bEndpointAddress;
}

static uint8_t lb_get_int_out(struct usbd_class_data *const c_data)
{
	struct lb_data *data = usbd_class_get_private(c_data);
	struct usbd_context *uds_ctx = usbd_class_get_ctx(c_data);
	struct loopback_desc *desc = data->desc;

	if (USBD_SUPPORTS_SUPER_SPEED && usbd_bus_speed(uds_ctx) == USBD_SPEED_SS) {
		return desc->if0_1_ss_int_out_ep.bEndpointAddress;
	}

	if (usbd_bus_speed(uds_ctx) == USBD_SPEED_HS) {
		return desc->if0_1_hs_int_out_ep.bEndpointAddress;
	}

	return desc->if0_1_int_out_ep.bEndpointAddress;
}

static uint8_t lb_get_int_in(struct usbd_class_data *const c_data)
{
	struct lb_data *data = usbd_class_get_private(c_data);
	struct usbd_context *uds_ctx = usbd_class_get_ctx(c_data);
	struct loopback_desc *desc = data->desc;

	if (USBD_SUPPORTS_SUPER_SPEED && usbd_bus_speed(uds_ctx) == USBD_SPEED_SS) {
		return desc->if0_1_ss_int_in_ep.bEndpointAddress;
	}

	if (usbd_bus_speed(uds_ctx) == USBD_SPEED_HS) {
		return desc->if0_1_hs_int_in_ep.bEndpointAddress;
	}

	return desc->if0_1_int_in_ep.bEndpointAddress;
}

static uint16_t lb_get_int_in_tpl(struct usbd_class_data *const c_data)
{
	struct lb_data *data = usbd_class_get_private(c_data);
	struct usbd_context *uds_ctx = usbd_class_get_ctx(c_data);
	struct loopback_desc *desc = data->desc;
	uint16_t mps;

	if (USBD_SUPPORTS_SUPER_SPEED && usbd_bus_speed(uds_ctx) == USBD_SPEED_SS) {
		return sys_le16_to_cpu(desc->if0_1_ss_int_in_comp.wBytesPerInterval);
	}

	if (USBD_SUPPORTS_HIGH_SPEED &&
	    usbd_bus_speed(uds_ctx) == USBD_SPEED_HS) {
		mps = sys_le16_to_cpu(desc->if0_1_hs_int_in_ep.wMaxPacketSize);
	} else {
		mps = sys_le16_to_cpu(desc->if0_1_int_in_ep.wMaxPacketSize);
	}

	return USB_MPS_TO_TPL(mps);
}

static uint16_t lb_get_int_out_tpl(struct usbd_class_data *const c_data)
{
	struct lb_data *data = usbd_class_get_private(c_data);
	struct usbd_context *uds_ctx = usbd_class_get_ctx(c_data);
	struct loopback_desc *desc = data->desc;
	uint16_t mps;

	if (USBD_SUPPORTS_SUPER_SPEED && usbd_bus_speed(uds_ctx) == USBD_SPEED_SS) {
		return sys_le16_to_cpu(desc->if0_1_ss_int_out_comp.wBytesPerInterval);
	}

	if (USBD_SUPPORTS_HIGH_SPEED &&
	    usbd_bus_speed(uds_ctx) == USBD_SPEED_HS) {
		mps = sys_le16_to_cpu(desc->if0_1_hs_int_out_ep.wMaxPacketSize);
	} else {
		mps = sys_le16_to_cpu(desc->if0_1_int_out_ep.wMaxPacketSize);
	}

	return USB_MPS_TO_TPL(mps);
}

static uint8_t lb_get_iso_out(struct usbd_class_data *const c_data)
{
	struct lb_data *data = usbd_class_get_private(c_data);
	struct usbd_context *uds_ctx = usbd_class_get_ctx(c_data);
	struct loopback_desc *desc = data->desc;

	if (USBD_SUPPORTS_SUPER_SPEED && usbd_bus_speed(uds_ctx) == USBD_SPEED_SS) {
		return desc->if0_1_ss_iso_out_ep.bEndpointAddress;
	}

	if (usbd_bus_speed(uds_ctx) == USBD_SPEED_HS) {
		return desc->if0_1_hs_iso_out_ep.bEndpointAddress;
	}

	return desc->if0_1_iso_out_ep.bEndpointAddress;
}

static uint8_t lb_get_iso_in(struct usbd_class_data *const c_data)
{
	struct lb_data *data = usbd_class_get_private(c_data);
	struct usbd_context *uds_ctx = usbd_class_get_ctx(c_data);
	struct loopback_desc *desc = data->desc;

	if (USBD_SUPPORTS_SUPER_SPEED && usbd_bus_speed(uds_ctx) == USBD_SPEED_SS) {
		return desc->if0_1_ss_iso_in_ep.bEndpointAddress;
	}

	if (usbd_bus_speed(uds_ctx) == USBD_SPEED_HS) {
		return desc->if0_1_hs_iso_in_ep.bEndpointAddress;
	}

	return desc->if0_1_iso_in_ep.bEndpointAddress;
}

static uint16_t lb_get_iso_in_tpl(struct usbd_class_data *const c_data)
{
	struct lb_data *data = usbd_class_get_private(c_data);
	struct usbd_context *uds_ctx = usbd_class_get_ctx(c_data);
	struct loopback_desc *desc = data->desc;
	uint16_t mps;

	if (USBD_SUPPORTS_SUPER_SPEED && usbd_bus_speed(uds_ctx) == USBD_SPEED_SS) {
		return sys_le16_to_cpu(desc->if0_1_ss_iso_in_comp.wBytesPerInterval);
	}

	if (USBD_SUPPORTS_HIGH_SPEED &&
	    usbd_bus_speed(uds_ctx) == USBD_SPEED_HS) {
		mps = sys_le16_to_cpu(desc->if0_1_hs_iso_in_ep.wMaxPacketSize);
	} else {
		mps = sys_le16_to_cpu(desc->if0_1_iso_in_ep.wMaxPacketSize);
	}

	return USB_MPS_TO_TPL(mps);
}

static uint16_t lb_get_iso_out_tpl(struct usbd_class_data *const c_data)
{
	struct lb_data *data = usbd_class_get_private(c_data);
	struct usbd_context *uds_ctx = usbd_class_get_ctx(c_data);
	struct loopback_desc *desc = data->desc;
	uint16_t mps;

	if (USBD_SUPPORTS_SUPER_SPEED && usbd_bus_speed(uds_ctx) == USBD_SPEED_SS) {
		return sys_le16_to_cpu(desc->if0_1_ss_iso_out_comp.wBytesPerInterval);
	}

	if (USBD_SUPPORTS_HIGH_SPEED &&
	    usbd_bus_speed(uds_ctx) == USBD_SPEED_HS) {
		mps = sys_le16_to_cpu(desc->if0_1_hs_iso_out_ep.wMaxPacketSize);
	} else {
		mps = sys_le16_to_cpu(desc->if0_1_iso_out_ep.wMaxPacketSize);
	}

	return USB_MPS_TO_TPL(mps);
}

/* The bulk endpoints have streams (only in the SuperSpeed configuration) */
static bool lb_streams(struct usbd_class_data *const c_data)
{
	return USBD_SUPPORTS_SUPER_SPEED && LB_SS_BULK_STREAMS != 0 &&
	       usbd_bus_speed(usbd_class_get_ctx(c_data)) == USBD_SPEED_SS;
}

/* Queue a stream transfer: OUT empty, IN with the data */
static int lb_enqueue_stream(struct usbd_class_data *const c_data, const uint8_t ep,
			     const uint16_t stream, const uint8_t *const data, const size_t len)
{
	struct net_buf *buf;
	int err;

	buf = usbd_ep_buf_alloc(c_data, ep, USB_EP_DIR_IS_IN(ep) ? len : LB_SS_STREAM_SIZE);
	if (buf == NULL) {
		LOG_ERR("Failed to allocate buffer for ep 0x%02x stream %u", ep, stream);
		return -ENOMEM;
	}

	udc_get_buf_info(buf)->stream_id = stream;
	if (USB_EP_DIR_IS_IN(ep)) {
		net_buf_add_mem(buf, data, len);
	}

	err = usbd_ep_enqueue(c_data, buf);
	if (err) {
		LOG_ERR("Failed to enqueue buffer for ep 0x%02x stream %u (%d)", ep, stream, err);
		net_buf_unref(buf);
	}

	return err;
}

/* Send a stream's OUT data back on the same stream, and wait for more */
static void lb_stream_done(struct usbd_class_data *const c_data, struct net_buf *const buf,
			   const int err)
{
	struct lb_data *data = usbd_class_get_private(c_data);
	struct udc_buf_info *bi = udc_get_buf_info(buf);
	const uint16_t stream = bi->stream_id;
	const uint8_t ep = bi->ep;

	if (err == 0 && ep == lb_get_bulk_out(c_data)) {
		(void)lb_enqueue_stream(c_data, lb_get_bulk_in(c_data), stream, buf->data,
					buf->len);
	}

	if (err != 0 && err != -ECONNABORTED) {
		LOG_ERR("Transfer ep 0x%02x stream %u, len %u failed (%d)", ep, stream, buf->len,
			err);
	}

	net_buf_unref(buf);
	if (err != -ECONNABORTED && ep == lb_get_bulk_out(c_data) &&
	    atomic_test_bit(&data->state, LB_FUNCTION_ENABLED)) {
		(void)lb_enqueue_stream(c_data, ep, stream, NULL, 0);
	}
}

/* Queue OUT transfers on the streams the host uses, 1 to last */
static int lb_streams_start(struct usbd_class_data *const c_data, const uint16_t last)
{
	struct lb_data *data = usbd_class_get_private(c_data);
	int err;

	if (!lb_streams(c_data) || !atomic_test_bit(&data->state, LB_FUNCTION_ENABLED) ||
	    last == 0U || last > BIT(LB_SS_BULK_STREAMS) || data->streams != 0U) {
		return -EINVAL;
	}

	data->streams = last;
	for (uint16_t s = 1U; s <= last; s++) {
		err = lb_enqueue_stream(c_data, lb_get_bulk_out(c_data), s, NULL, 0);
		if (err != 0) {
			return err;
		}
	}

	return 0;
}

static int lb_enqueue(struct usbd_class_data *const c_data, const uint8_t ep,
		      const size_t size)
{
	struct net_buf *buf;
	int err;

	buf = usbd_ep_buf_alloc(c_data, ep, size);
	if (buf == NULL) {
		LOG_ERR("Failed to allocate buffer for ep 0x%02x", ep);
		return -ENOMEM;
	}

	/* IN endpoints are filled from lb_buf. */
	if (USB_EP_DIR_IS_IN(ep)) {
		net_buf_add_mem(buf, lb_buf, MIN(size, net_buf_tailroom(buf)));
	}

	err = usbd_ep_enqueue(c_data, buf);
	if (err) {
		LOG_ERR("Failed to enqueue buffer for ep 0x%02x (%d)", ep, err);
		net_buf_unref(buf);
	}

	return err;
}

static int lb_submit(struct usbd_class_data *const c_data, const uint8_t ep,
		     const size_t size, const int engaged_bit)
{
	struct lb_data *data = usbd_class_get_private(c_data);
	int err;

	if (!atomic_test_bit(&data->state, LB_FUNCTION_ENABLED)) {
		return -EPERM;
	}

	if (atomic_test_and_set_bit(&data->state, engaged_bit)) {
		LOG_DBG("Endpoint 0x%02x already engaged", ep);
		return -EBUSY;
	}

	err = lb_enqueue(c_data, ep, size);
	if (err) {
		atomic_clear_bit(&data->state, engaged_bit);
	}

	return err;
}

/* Free one of the two ISO slots */
static void lb_clear_iso_bits(struct usbd_class_data *const c_data,
			      const int first_bit, const int second_bit)
{
	struct lb_data *data = usbd_class_get_private(c_data);

	if (!atomic_test_and_clear_bit(&data->state, first_bit)) {
		atomic_clear_bit(&data->state, second_bit);
	}
}

/* Double-buffered submit for the ISO endpoints */
static int lb_submit_iso(struct usbd_class_data *const c_data, const uint8_t ep,
			 const size_t size, const int first_bit,
			 const int second_bit)
{
	struct lb_data *data = usbd_class_get_private(c_data);
	int bit = first_bit;
	int err;

	if (!atomic_test_bit(&data->state, LB_FUNCTION_ENABLED)) {
		return -EPERM;
	}

	if (atomic_test_and_set_bit(&data->state, first_bit)) {
		bit = second_bit;
		if (atomic_test_and_set_bit(&data->state, second_bit)) {
			/* Both buffers already enqueued */
			return -EBUSY;
		}
	}

	err = lb_enqueue(c_data, ep, size);
	if (err) {
		atomic_clear_bit(&data->state, bit);
	}

	return err;
}

static int lb_submit_bulk_out(struct usbd_class_data *const c_data)
{
	return lb_submit(c_data, lb_get_bulk_out(c_data),
			 sizeof(lb_buf), LB_FUNCTION_OUT_ENGAGED);
}

static int lb_submit_bulk_in(struct usbd_class_data *const c_data)
{
	return lb_submit(c_data, lb_get_bulk_in(c_data),
			 sizeof(lb_buf), LB_FUNCTION_IN_ENGAGED);
}

static int lb_submit_int_out(struct usbd_class_data *const c_data)
{
	return lb_submit(c_data, lb_get_int_out(c_data),
			 lb_get_int_out_tpl(c_data), LB_FUNCTION_INT_OUT_ENGAGED);
}

static int lb_submit_int_in(struct usbd_class_data *const c_data)
{
	return lb_submit(c_data, lb_get_int_in(c_data),
			 lb_get_int_in_tpl(c_data), LB_FUNCTION_INT_IN_ENGAGED);
}

static int lb_submit_iso_out(struct usbd_class_data *const c_data)
{
	return lb_submit_iso(c_data, lb_get_iso_out(c_data),
			     lb_get_iso_out_tpl(c_data),
			     LB_FUNCTION_ISO_OUT_1_ENGAGED,
			     LB_FUNCTION_ISO_OUT_2_ENGAGED);
}

static int lb_submit_iso_in(struct usbd_class_data *const c_data)
{
	return lb_submit_iso(c_data, lb_get_iso_in(c_data),
			     lb_get_iso_in_tpl(c_data),
			     LB_FUNCTION_ISO_IN_1_ENGAGED,
			     LB_FUNCTION_ISO_IN_2_ENGAGED);
}

static int lb_request_handler(struct usbd_class_data *const c_data,
			      struct net_buf *const buf, const int err)
{
	struct udc_buf_info *bi = (struct udc_buf_info *)net_buf_user_data(buf);
	struct lb_data *data = usbd_class_get_private(c_data);
	const size_t len = buf->len;
	const uint8_t ep = bi->ep;
	int ret = 0;

	if (lb_streams(c_data) && (ep == lb_get_bulk_out(c_data) || ep == lb_get_bulk_in(c_data))) {
		lb_stream_done(c_data, buf, err);
		return 0;
	}

	if (bi->ep == lb_get_bulk_out(c_data)) {
		atomic_clear_bit(&data->state, LB_FUNCTION_OUT_ENGAGED);
		if (err == 0) {
			memcpy(lb_buf, buf->data, MIN(sizeof(lb_buf), buf->len));
		}
	}

	if (bi->ep == lb_get_bulk_in(c_data)) {
		atomic_clear_bit(&data->state, LB_FUNCTION_IN_ENGAGED);
	}

	if (bi->ep == lb_get_int_out(c_data)) {
		atomic_clear_bit(&data->state, LB_FUNCTION_INT_OUT_ENGAGED);
		if (err == 0) {
			memcpy(lb_buf, buf->data, MIN(sizeof(lb_buf), buf->len));
		}
	}

	if (bi->ep == lb_get_int_in(c_data)) {
		atomic_clear_bit(&data->state, LB_FUNCTION_INT_IN_ENGAGED);
	}

	if (IS_ENABLED(CONFIG_USBD_LOOPBACK_ENABLE_ISO) &&
	    (bi->ep == lb_get_iso_out(c_data))) {
		lb_clear_iso_bits(c_data, LB_FUNCTION_ISO_OUT_1_ENGAGED,
				  LB_FUNCTION_ISO_OUT_2_ENGAGED);
		if (err == 0) {
			memcpy(lb_buf, buf->data, MIN(sizeof(lb_buf), buf->len));
		}
	}

	if (IS_ENABLED(CONFIG_USBD_LOOPBACK_ENABLE_ISO) &&
	    (bi->ep == lb_get_iso_in(c_data))) {
		lb_clear_iso_bits(c_data, LB_FUNCTION_ISO_IN_1_ENGAGED,
				  LB_FUNCTION_ISO_IN_2_ENGAGED);
	}

	net_buf_unref(buf);
	if (err == -ECONNABORTED) {
		LOG_INF("Transfer ep 0x%02x, len %zu cancelled", ep, len);
	} else if (err != 0) {
		/* Do not propagate any errors. Just keep going */
		LOG_ERR("Transfer ep 0x%02x, len %zu failed (%d)", ep, len, err);
	} else {
		LOG_DBG("Transfer ep 0x%02x, len %zu finished", ep, len);
	}

	if (!atomic_test_bit(&data->state, LB_FUNCTION_BULK_MANUAL)) {
		if (ep == lb_get_bulk_out(c_data)) {
			lb_submit_bulk_out(c_data);
		}

		if (ep == lb_get_bulk_in(c_data)) {
			lb_submit_bulk_in(c_data);
		}
	}

	if (ep == lb_get_int_out(c_data)) {
		lb_submit_int_out(c_data);
	}

	if (ep == lb_get_int_in(c_data)) {
		lb_submit_int_in(c_data);
	}

	/* ISO endpoints are enqueued from the SOF callback */

	return ret;
}

/* Re-submit ISO transfers at the start of each frame */
static void lb_sof(struct usbd_class_data *const c_data)
{
	if (IS_ENABLED(CONFIG_USBD_LOOPBACK_ENABLE_ISO)) {
		lb_submit_iso_out(c_data);
		lb_submit_iso_out(c_data);

		lb_submit_iso_in(c_data);
		lb_submit_iso_in(c_data);
	}
}

static void lb_update(struct usbd_class_data *c_data,
		      uint8_t iface, uint8_t alternate)
{
	struct lb_data *const data = usbd_class_get_private(c_data);
	struct loopback_desc *const desc = data->desc;
	uint8_t my_iface = desc->if0_1.bInterfaceNumber;

	LOG_DBG("Instance %p, interface %u alternate %u changed",
		c_data, iface, alternate);

	if (my_iface == iface) {
		data->streams = 0U;
	}

	if (my_iface == iface && alternate == 1) {
		atomic_set_bit(&data->state, LB_FUNCTION_ENABLED);

		/* With streams, OUT transfers wait for LB_VENDOR_REQ_STREAMS */
		if (!lb_streams(c_data) &&
		    !atomic_test_bit(&data->state, LB_FUNCTION_BULK_MANUAL)) {
			lb_submit_bulk_out(c_data);
			lb_submit_bulk_in(c_data);
		}

		lb_submit_int_out(c_data);
		lb_submit_int_in(c_data);
	} else {
		atomic_clear_bit(&data->state, LB_FUNCTION_ENABLED);
	}

	/* ISO endpoints are enqueued from the SOF callback */
}

static struct net_buf *lb_control_to_host(struct usbd_class_data *c_data,
					  const struct usb_setup_packet *const setup)
{
	if (setup->RequestType.recipient != USB_REQTYPE_RECIPIENT_DEVICE) {
		return NULL;
	}

	if (setup->bRequest == LB_VENDOR_REQ_IN) {
		struct net_buf *buf;
		uint16_t len = MIN(sizeof(lb_buf), setup->wLength);

		buf = usbd_ep_ctrl_data_in_alloc(usbd_class_get_ctx(c_data), len);
		if (buf == NULL) {
			return NULL;
		}

		net_buf_add_mem(buf, lb_buf, len);

		LOG_DBG("Device-to-Host, wLength %u | %u", setup->wLength, len);

		return buf;
	}

	LOG_ERR("Class request 0x%x not supported", setup->bRequest);

	return NULL;
}

static int lb_control_to_dev(struct usbd_class_data *c_data,
			     const struct usb_setup_packet *const setup,
			     const struct net_buf *const buf)
{
	if (setup->RequestType.recipient != USB_REQTYPE_RECIPIENT_DEVICE) {
		return -ENOTSUP;
	}

	if (setup->bRequest == LB_VENDOR_REQ_STREAMS && setup->wLength == 0) {
		return lb_streams_start(c_data, setup->wValue);
	}

	if (setup->wLength == 0) {
		return -ENOTSUP;
	}

	if (buf == NULL) {
		/* Data OUT can be received */
		return 0;
	}

	if (setup->bRequest == LB_VENDOR_REQ_OUT) {
		LOG_DBG("Host-to-Device, wLength %u | %zu", setup->wLength,
			MIN(sizeof(lb_buf), buf->len));
		memcpy(lb_buf, buf->data, MIN(sizeof(lb_buf), buf->len));
		return 0;
	}

	LOG_ERR("Class request 0x%x not supported", setup->bRequest);
	return -ENOTSUP;
}

static const void *lb_get_desc(struct usbd_class_data *const c_data,
			       const enum usbd_speed speed)
{
	struct lb_data *data = usbd_class_get_private(c_data);

	if (USBD_SUPPORTS_SUPER_SPEED && speed == USBD_SPEED_SS) {
		return data->ss_desc;
	}

	if (USBD_SUPPORTS_HIGH_SPEED && speed == USBD_SPEED_HS) {
		return data->hs_desc;
	}

	return data->fs_desc;
}

static void lb_enable(struct usbd_class_data *const c_data)
{
	LOG_INF("Enable %s", c_data->name);
}

static void lb_disable(struct usbd_class_data *const c_data)
{
	struct lb_data *data = usbd_class_get_private(c_data);

	atomic_clear_bit(&data->state, LB_FUNCTION_ENABLED);
	data->streams = 0U;
	LOG_INF("Disable %s", c_data->name);
}

static int lb_init(struct usbd_class_data *c_data)
{
	LOG_DBG("Init class instance %p", c_data);

	return 0;
}

static const struct usbd_class_api lb_api = {
	.update = lb_update,
	.sof = lb_sof,
	.control_to_host = lb_control_to_host,
	.control_to_dev = lb_control_to_dev,
	.request = lb_request_handler,
	.get_desc = lb_get_desc,
	.enable = lb_enable,
	.disable = lb_disable,
	.init = lb_init,
};

#define DEFINE_LOOPBACK_DESCRIPTOR(x, _)					\
static struct loopback_desc lb_desc_##x = {					\
	/* Interface descriptor 0 */						\
	.if0 = {								\
		.bLength = sizeof(struct usb_if_descriptor),			\
		.bDescriptorType = USB_DESC_INTERFACE,				\
		.bInterfaceNumber = 0,						\
		.bAlternateSetting = 0,						\
		.bNumEndpoints = 0,						\
		.bInterfaceClass = USB_BCC_VENDOR,				\
		.bInterfaceSubClass = 0,					\
		.bInterfaceProtocol = 0,					\
		.iInterface = 0,						\
	},									\
										\
	.if0_1 = {								\
		.bLength = sizeof(struct usb_if_descriptor),			\
		.bDescriptorType = USB_DESC_INTERFACE,				\
		.bInterfaceNumber = 0,						\
		.bAlternateSetting = 1,						\
		.bNumEndpoints =						\
		COND_CODE_1(CONFIG_USBD_LOOPBACK_ENABLE_ISO, (6,), (4,))	\
		.bInterfaceClass = USB_BCC_VENDOR,				\
		.bInterfaceSubClass = 0,					\
		.bInterfaceProtocol = 0,					\
		.iInterface = 0,						\
	},									\
										\
	/* Data Endpoint OUT */							\
	.if0_1_out_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x01,					\
		.bmAttributes = USB_EP_TYPE_BULK,				\
		.wMaxPacketSize = sys_cpu_to_le16(64U),				\
		.bInterval = 0x00,						\
	},									\
										\
	/* Data Endpoint IN */							\
	.if0_1_in_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x81,					\
		.bmAttributes = USB_EP_TYPE_BULK,				\
		.wMaxPacketSize = sys_cpu_to_le16(64U),				\
		.bInterval = 0x00,						\
	},									\
										\
	/* Data Endpoint OUT */							\
	.if0_1_hs_out_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x01,					\
		.bmAttributes = USB_EP_TYPE_BULK,				\
		.wMaxPacketSize = sys_cpu_to_le16(512),				\
		.bInterval = 0x00,						\
	},									\
										\
	/* Data Endpoint IN */							\
	.if0_1_hs_in_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x81,					\
		.bmAttributes = USB_EP_TYPE_BULK,				\
		.wMaxPacketSize = sys_cpu_to_le16(512),				\
		.bInterval = 0x00,						\
	},									\
										\
	/* Interface Interrupt Endpoint OUT */					\
	.if0_1_int_out_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x02,					\
		.bmAttributes = USB_EP_TYPE_INTERRUPT,				\
		.wMaxPacketSize = sys_cpu_to_le16(LB_FS_INT_EP_MPS),		\
		.bInterval = USB_FS_INT_EP_INTERVAL(1000),			\
	},									\
										\
	/* Interrupt Interrupt Endpoint IN */					\
	.if0_1_int_in_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x82,					\
		.bmAttributes = USB_EP_TYPE_INTERRUPT,				\
		.wMaxPacketSize = sys_cpu_to_le16(LB_FS_INT_EP_MPS),		\
		.bInterval = USB_FS_INT_EP_INTERVAL(1000),			\
	},									\
										\
	/* Interface Interrupt Endpoint OUT */					\
	.if0_1_hs_int_out_ep = {						\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x02,					\
		.bmAttributes = USB_EP_TYPE_INTERRUPT,				\
		.wMaxPacketSize = sys_cpu_to_le16(LB_HS_INT_OUT_EP_MPS),	\
		.bInterval = USB_HS_INT_EP_INTERVAL(LB_HS_INT_OUT_EP_INTERVAL),	\
	},									\
										\
	/* Interrupt Interrupt Endpoint IN */					\
	.if0_1_hs_int_in_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x82,					\
		.bmAttributes = USB_EP_TYPE_INTERRUPT,				\
		.wMaxPacketSize = sys_cpu_to_le16(LB_HS_INT_IN_EP_MPS),		\
		.bInterval = USB_HS_INT_EP_INTERVAL(LB_HS_INT_IN_EP_INTERVAL),	\
	},									\
										\
	.if0_1_iso_in_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x83,					\
		.bmAttributes = USB_EP_TYPE_ISO,				\
		.wMaxPacketSize = sys_cpu_to_le16(LB_FS_ISO_EP_MPS),		\
		.bInterval = USB_FS_ISO_EP_INTERVAL(1000),			\
	},									\
										\
	.if0_1_iso_out_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x03,					\
		.bmAttributes = USB_EP_TYPE_ISO,				\
		.wMaxPacketSize = sys_cpu_to_le16(LB_FS_ISO_EP_MPS),		\
		.bInterval = USB_FS_ISO_EP_INTERVAL(1000),			\
	},									\
										\
	.if0_1_hs_iso_in_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x83,					\
		.bmAttributes = USB_EP_TYPE_ISO,				\
		.wMaxPacketSize = sys_cpu_to_le16(LB_HS_ISO_IN_EP_MPS),		\
		.bInterval = USB_HS_ISO_EP_INTERVAL(LB_HS_ISO_IN_EP_INTERVAL),	\
	},									\
										\
	.if0_1_hs_iso_out_ep = {						\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x03,					\
		.bmAttributes = USB_EP_TYPE_ISO,				\
		.wMaxPacketSize = sys_cpu_to_le16(LB_HS_ISO_OUT_EP_MPS),	\
		.bInterval = USB_HS_ISO_EP_INTERVAL(LB_HS_ISO_OUT_EP_INTERVAL),	\
	},									\
										\
	/* SuperSpeed endpoints, each followed by its companion */		\
	.if0_1_ss_out_ep = {								\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x01,					\
		.bmAttributes = USB_EP_TYPE_BULK,				\
		.wMaxPacketSize = sys_cpu_to_le16(1024U),	\
		.bInterval = 0x00,	\
	},									\
										\
	.if0_1_ss_out_comp = {							\
		.bLength = sizeof(struct usb_ss_ep_companion_descriptor),	\
		.bDescriptorType = USB_DESC_SS_ENDPOINT_COMPANION,		\
		.bMaxBurst = LB_SS_BULK_EP_BURST,				\
		.bmAttributes = LB_SS_BULK_STREAMS,				\
		.wBytesPerInterval = sys_cpu_to_le16(0),	\
	},									\
										\
	.if0_1_ss_in_ep = {								\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x81,					\
		.bmAttributes = USB_EP_TYPE_BULK,				\
		.wMaxPacketSize = sys_cpu_to_le16(1024U),	\
		.bInterval = 0x00,	\
	},									\
										\
	.if0_1_ss_in_comp = {							\
		.bLength = sizeof(struct usb_ss_ep_companion_descriptor),	\
		.bDescriptorType = USB_DESC_SS_ENDPOINT_COMPANION,		\
		.bMaxBurst = LB_SS_BULK_EP_BURST,				\
		.bmAttributes = LB_SS_BULK_STREAMS,				\
		.wBytesPerInterval = sys_cpu_to_le16(0),	\
	},									\
										\
	.if0_1_ss_int_out_ep = {								\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x02,					\
		.bmAttributes = USB_EP_TYPE_INTERRUPT,				\
		.wMaxPacketSize = sys_cpu_to_le16(LB_SS_EP_MPS(LB_HS_INT_OUT_EP_TPL)),	\
		.bInterval = USB_HS_INT_EP_INTERVAL(LB_HS_INT_OUT_EP_INTERVAL),	\
	},									\
										\
	.if0_1_ss_int_out_comp = {							\
		.bLength = sizeof(struct usb_ss_ep_companion_descriptor),	\
		.bDescriptorType = USB_DESC_SS_ENDPOINT_COMPANION,		\
		.bMaxBurst = LB_SS_EP_BURST(LB_HS_INT_OUT_EP_TPL, 1U),				\
		.bmAttributes = 0,						\
		.wBytesPerInterval = sys_cpu_to_le16(LB_HS_INT_OUT_EP_TPL),	\
	},									\
										\
	.if0_1_ss_int_in_ep = {								\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x82,					\
		.bmAttributes = USB_EP_TYPE_INTERRUPT,				\
		.wMaxPacketSize = sys_cpu_to_le16(LB_SS_EP_MPS(LB_HS_INT_IN_EP_TPL)),	\
		.bInterval = USB_HS_INT_EP_INTERVAL(LB_HS_INT_IN_EP_INTERVAL),	\
	},									\
										\
	.if0_1_ss_int_in_comp = {							\
		.bLength = sizeof(struct usb_ss_ep_companion_descriptor),	\
		.bDescriptorType = USB_DESC_SS_ENDPOINT_COMPANION,		\
		.bMaxBurst = LB_SS_EP_BURST(LB_HS_INT_IN_EP_TPL, 1U),				\
		.bmAttributes = 0,						\
		.wBytesPerInterval = sys_cpu_to_le16(LB_HS_INT_IN_EP_TPL),	\
	},									\
										\
	.if0_1_ss_iso_in_ep = {								\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x83,					\
		.bmAttributes = USB_EP_TYPE_ISO,				\
		.wMaxPacketSize = sys_cpu_to_le16(LB_SS_EP_MPS(LB_SS_ISO_IN_EP_TPL)),	\
		.bInterval = USB_HS_ISO_EP_INTERVAL(					\
			LB_SS_ISO_EP_INTERVAL(LB_SS_ISO_IN_EP_TPL)),			\
	},									\
										\
	.if0_1_ss_iso_in_comp = {							\
		.bLength = sizeof(struct usb_ss_ep_companion_descriptor),	\
		.bDescriptorType = USB_DESC_SS_ENDPOINT_COMPANION,		\
		.bMaxBurst = LB_SS_EP_BURST(LB_SS_ISO_IN_EP_TPL, LB_SS_ISO_MULT),	\
		.bmAttributes = LB_SS_ISO_MULT - 1U,				\
		.wBytesPerInterval = sys_cpu_to_le16(LB_SS_ISO_IN_EP_TPL),	\
	},									\
										\
	.if0_1_ss_iso_out_ep = {								\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x03,					\
		.bmAttributes = USB_EP_TYPE_ISO,				\
		.wMaxPacketSize = sys_cpu_to_le16(LB_SS_EP_MPS(LB_SS_ISO_OUT_EP_TPL)),	\
		.bInterval = USB_HS_ISO_EP_INTERVAL(					\
			LB_SS_ISO_EP_INTERVAL(LB_SS_ISO_OUT_EP_TPL)),			\
	},									\
										\
	.if0_1_ss_iso_out_comp = {							\
		.bLength = sizeof(struct usb_ss_ep_companion_descriptor),	\
		.bDescriptorType = USB_DESC_SS_ENDPOINT_COMPANION,		\
		.bMaxBurst = LB_SS_EP_BURST(LB_SS_ISO_OUT_EP_TPL, LB_SS_ISO_MULT),	\
		.bmAttributes = LB_SS_ISO_MULT - 1U,				\
		.wBytesPerInterval = sys_cpu_to_le16(LB_SS_ISO_OUT_EP_TPL),	\
	},									\
										\
	/* Termination descriptor */						\
	.nil_desc = {								\
		.bLength = 0,							\
		.bDescriptorType = 0,						\
	},									\
};										\
										\
const static struct usb_desc_header *const lb_fs_desc_##x[] = {			\
	(struct usb_desc_header *) &lb_desc_##x.if0,				\
	(struct usb_desc_header *) &lb_desc_##x.if0_1,				\
	(struct usb_desc_header *) &lb_desc_##x.if0_1_in_ep,			\
	(struct usb_desc_header *) &lb_desc_##x.if0_1_out_ep,			\
	(struct usb_desc_header *) &lb_desc_##x.if0_1_int_in_ep,		\
	(struct usb_desc_header *) &lb_desc_##x.if0_1_int_out_ep,		\
COND_CODE_1(CONFIG_USBD_LOOPBACK_ENABLE_ISO,					\
	((struct usb_desc_header *) &lb_desc_##x.if0_1_iso_in_ep,		\
	 (struct usb_desc_header *) &lb_desc_##x.if0_1_iso_out_ep,),		\
())										\
	(struct usb_desc_header *) &lb_desc_##x.nil_desc,			\
};										\
										\
const static struct usb_desc_header *const lb_hs_desc_##x[] = {			\
	(struct usb_desc_header *) &lb_desc_##x.if0,				\
	(struct usb_desc_header *) &lb_desc_##x.if0_1,				\
	(struct usb_desc_header *) &lb_desc_##x.if0_1_hs_in_ep,			\
	(struct usb_desc_header *) &lb_desc_##x.if0_1_hs_out_ep,		\
	(struct usb_desc_header *) &lb_desc_##x.if0_1_hs_int_in_ep,		\
	(struct usb_desc_header *) &lb_desc_##x.if0_1_hs_int_out_ep,		\
COND_CODE_1(CONFIG_USBD_LOOPBACK_ENABLE_ISO,					\
	((struct usb_desc_header *) &lb_desc_##x.if0_1_hs_iso_in_ep,		\
	 (struct usb_desc_header *) &lb_desc_##x.if0_1_hs_iso_out_ep,),		\
())										\
	(struct usb_desc_header *) &lb_desc_##x.nil_desc,			\
};										\
										\
const static struct usb_desc_header *const lb_ss_desc_##x[] = {			\
	(struct usb_desc_header *) &lb_desc_##x.if0,				\
	(struct usb_desc_header *) &lb_desc_##x.if0_1,				\
	(struct usb_desc_header *) &lb_desc_##x.if0_1_ss_in_ep,			\
	(struct usb_desc_header *) &lb_desc_##x.if0_1_ss_in_comp,		\
	(struct usb_desc_header *) &lb_desc_##x.if0_1_ss_out_ep,		\
	(struct usb_desc_header *) &lb_desc_##x.if0_1_ss_out_comp,		\
	(struct usb_desc_header *) &lb_desc_##x.if0_1_ss_int_in_ep,		\
	(struct usb_desc_header *) &lb_desc_##x.if0_1_ss_int_in_comp,		\
	(struct usb_desc_header *) &lb_desc_##x.if0_1_ss_int_out_ep,		\
	(struct usb_desc_header *) &lb_desc_##x.if0_1_ss_int_out_comp,		\
COND_CODE_1(CONFIG_USBD_LOOPBACK_ENABLE_ISO,					\
	((struct usb_desc_header *) &lb_desc_##x.if0_1_ss_iso_in_ep,		\
	 (struct usb_desc_header *) &lb_desc_##x.if0_1_ss_iso_in_comp,		\
	 (struct usb_desc_header *) &lb_desc_##x.if0_1_ss_iso_out_ep,		\
	 (struct usb_desc_header *) &lb_desc_##x.if0_1_ss_iso_out_comp,),	\
())										\
	(struct usb_desc_header *)&lb_desc_##x.nil_desc,			\
};


#define DEFINE_LOOPBACK_CLASS_DATA(x, _)					\
	static struct lb_data lb_data_##x = {					\
		.desc = &lb_desc_##x,						\
		.fs_desc = lb_fs_desc_##x,					\
		.hs_desc = lb_hs_desc_##x,					\
		.ss_desc = lb_ss_desc_##x,					\
	};									\
										\
	USBD_DEFINE_CLASS(loopback_##x, &lb_api, &lb_data_##x, &lb_vregs);

LISTIFY(CONFIG_USBD_LOOPBACK_INSTANCES_COUNT, DEFINE_LOOPBACK_DESCRIPTOR, ())
LISTIFY(CONFIG_USBD_LOOPBACK_INSTANCES_COUNT, DEFINE_LOOPBACK_CLASS_DATA, ())

#if CONFIG_USBD_SHELL

/*
 * Device and Host Troubleshooting Shell Commands
 *
 * When set to manual mode, the function does not automatically submit new
 * transfers. The user can manually enqueue or not enqueue new transfers, so
 * the NAK behavior can also be tested.
 *
 * Only bulk endpoints are supported at this time.
 */

static void set_manual(struct usbd_class_data *const c_data, const bool on)
{
	struct lb_data *data = usbd_class_get_private(c_data);

	if (on) {
		atomic_set_bit(&data->state, LB_FUNCTION_BULK_MANUAL);
	} else {
		atomic_clear_bit(&data->state, LB_FUNCTION_BULK_MANUAL);
	}
}

static struct usbd_class_node *lb_get_node(const struct shell *const sh,
					   const char *const name)
{
	STRUCT_SECTION_FOREACH_ALTERNATE(usbd_class_fs, usbd_class_node, c_nd) {
		if (strcmp(c_nd->c_data->name, name) == 0) {
			return c_nd;
		}
	}

	shell_error(sh, "Function %s could not be found", name);

	return NULL;
}

static int cmd_manual_on(const struct shell *sh, size_t argc, char **argv)
{
	struct usbd_class_node *c_nd;

	c_nd = lb_get_node(sh, argv[1]);
	if (c_nd == NULL) {
		return ENODEV;
	}

	shell_print(sh, "%s bulk transfers can be submitted from the shell", argv[1]);
	set_manual(c_nd->c_data, true);

	return 0;
}

static int cmd_manual_off(const struct shell *sh, size_t argc, char **argv)
{
	struct usbd_class_node *c_nd;

	c_nd = lb_get_node(sh, argv[1]);
	if (c_nd == NULL) {
		return ENODEV;
	}

	shell_print(sh, "%s bulk endpoints are automatically engaged", argv[1]);
	set_manual(c_nd->c_data, false);

	return 0;
}

static int cmd_enqueue_out(const struct shell *sh, size_t argc, char **argv)
{
	struct usbd_class_node *c_nd;
	int err;

	c_nd = lb_get_node(sh, argv[1]);
	if (c_nd == NULL) {
		return ENODEV;
	}

	err = lb_submit_bulk_out(c_nd->c_data);
	if (err == -EPERM) {
		shell_error(sh, "%s is not enabled", argv[1]);
	} else if (err == -EBUSY) {
		shell_error(sh, "%s bulk OUT endpoint is busy", argv[1]);
	} else if (err == -ENOMEM) {
		shell_error(sh, "%s failed to allocate transfer", argv[1]);
	} else if (err) {
		shell_error(sh, "%s failed to enqueue transfer", argv[1]);
	} else {
		shell_print(sh, "%s, new transfer enqueued", argv[1]);
	}

	return err;
}

static int cmd_enqueue_in(const struct shell *sh, size_t argc, char **argv)
{
	struct usbd_class_node *c_nd;
	int err;

	c_nd = lb_get_node(sh, argv[1]);
	if (c_nd == NULL) {
		return ENODEV;
	}

	err = lb_submit_bulk_in(c_nd->c_data);
	if (err == -EPERM) {
		shell_error(sh, "%s is not enabled", argv[1]);
	} else if (err == -EBUSY) {
		shell_error(sh, "%s bulk IN endpoint is busy", argv[1]);
	} else if (err == -ENOMEM) {
		shell_error(sh, "%s failed to allocate transfer", argv[1]);
	} else if (err) {
		shell_error(sh, "%s failed to enqueue transfer", argv[1]);
	} else {
		shell_print(sh, "%s, new transfer enqueued", argv[1]);
	}

	return err;
}

static void lb_node_name_lookup(size_t idx, struct shell_static_entry *entry)
{
	size_t match_idx = 0;

	entry->syntax = NULL;
	entry->handler = NULL;
	entry->help = NULL;
	entry->subcmd = NULL;

	STRUCT_SECTION_FOREACH_ALTERNATE(usbd_class_fs, usbd_class_node, c_nd) {
		if (c_nd->c_data->name != NULL && strlen(c_nd->c_data->name) != 0) {
			if (match_idx == idx) {
				entry->syntax = c_nd->c_data->name;
				break;
			}

			++match_idx;
		}
	}
}

SHELL_DYNAMIC_CMD_CREATE(dsub_node_name, lb_node_name_lookup);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_cmd_manual,
	SHELL_CMD_ARG(off, &dsub_node_name, "<function name>", cmd_manual_off, 2, 0),
	SHELL_CMD_ARG(on, &dsub_node_name, "<function name>", cmd_manual_on, 2, 0),
	SHELL_SUBCMD_SET_END
);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_cmd_enqueue,
	SHELL_CMD_ARG(out, &dsub_node_name, "<function name>", cmd_enqueue_out, 2, 0),
	SHELL_CMD_ARG(in, &dsub_node_name, "<function name>", cmd_enqueue_in, 2, 0),
	SHELL_SUBCMD_SET_END
);

SHELL_STATIC_SUBCMD_SET_CREATE(lb_bulk_cmds,
	SHELL_CMD_ARG(manual, &sub_cmd_manual, "off  on", NULL, 2, 0),
	SHELL_CMD_ARG(enqueue, &sub_cmd_enqueue, "out  in", NULL, 2, 0),
	SHELL_SUBCMD_SET_END
);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_lb_cmds,
	SHELL_CMD_ARG(bulk, &lb_bulk_cmds, "bulk endpoint commands", NULL, 2, 0),
	SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(lb, &sub_lb_cmds, "USB device loopback function commands", NULL);

#endif
