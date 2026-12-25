/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * Infineon EZ-USB FX3 P-Port mailboxes as an MBOX controller with one
 * channel of up to 8 bytes each way (FX3 TRM 10.6.2, 10.6.5, 10.6.6, 10.8.10,
 * 10.8.14, 10.8.15).
 *
 * An external processor on a GPIF II interface in P-Port mode writes a
 * message into PP_WR_MAILBOX; writing its high word sets PIB_INTR.WR_MB_FULL.
 * The firmware reads the message from PIB_WR_MAILBOX and clears
 * WR_MB_FULL, which sets PP_EVENT.WR_MB_EMPTY for the next one. The other
 * way, the firmware writes PIB_RD_MAILBOX (low word, then high word, as the
 * FX3 SDK does) and the processor sees PP_EVENT.RD_MB_FULL; once it has
 * read the message and cleared that, PIB_INTR.RD_MB_EMPTY sets.
 *
 * Bytes 0-3 of a message are the low word, bytes 4-7 the high word, each
 * little-endian; shorter messages are sent padded with zeros, and received
 * messages are always 8 bytes.
 *
 * The mailbox interrupts are PIB_INTR sources, handled through the GPIF II
 * driver of the same block, the parent node.
 *
 * Untested: it needs an external processor on the GPIF II interface.
 */

#define DT_DRV_COMPAT infineon_fx3_mbox

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/mbox.h>
#include <zephyr/drivers/misc/infineon_fx3_gpif/infineon_fx3_gpif.h>
#include <zephyr/irq.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/sys_io.h>

#define PIB_INTR(b)       ((b) + 0x04U)
#define PIB_RD_MAILBOX(b) ((b) + 0x10U) /* then the high word */
#define PIB_WR_MAILBOX(b) ((b) + 0x18U) /* then the high word */
#define MBOX_MTU          8U

struct fx3_mbox_config {
	uintptr_t base;
	const struct device *gpif;
};

struct fx3_mbox_data {
	mbox_callback_t cb;
	void *user_data;
	bool rx_enabled;
	bool rd_empty;
};

static uint32_t fx3_mbox_mask(const struct fx3_mbox_data *data)
{
	return FX3_GPIF_PIB_INTR_RD_MB_EMPTY |
	       (data->rx_enabled ? FX3_GPIF_PIB_INTR_WR_MB_FULL : 0U);
}

/* PIB_INTR mailbox sources, in interrupt context (from the GPIF driver) */
static void fx3_mbox_handler(const struct device *gpif, uint32_t intr, void *user_data)
{
	const struct device *dev = user_data;
	const struct fx3_mbox_config *cfg = dev->config;
	struct fx3_mbox_data *data = dev->data;

	ARG_UNUSED(gpif);

	if ((intr & FX3_GPIF_PIB_INTR_RD_MB_EMPTY) != 0U) {
		data->rd_empty = true;
		sys_write32(FX3_GPIF_PIB_INTR_RD_MB_EMPTY, PIB_INTR(cfg->base));
	}
	if ((intr & FX3_GPIF_PIB_INTR_WR_MB_FULL) != 0U) {
		uint8_t buf[MBOX_MTU];
		struct mbox_msg msg = {.data = buf, .size = sizeof(buf)};

		sys_put_le32(sys_read32(PIB_WR_MAILBOX(cfg->base)), &buf[0]);
		sys_put_le32(sys_read32(PIB_WR_MAILBOX(cfg->base) + 4U), &buf[4]);
		if (data->cb != NULL) {
			data->cb(dev, 0, data->user_data, &msg);
		}
		/* Read: the processor may send the next message */
		sys_write32(FX3_GPIF_PIB_INTR_WR_MB_FULL, PIB_INTR(cfg->base));
	}
}

static int fx3_mbox_send(const struct device *dev, mbox_channel_id_t channel_id,
			 const struct mbox_msg *msg)
{
	const struct fx3_mbox_config *cfg = dev->config;
	struct fx3_mbox_data *data = dev->data;
	uint8_t buf[MBOX_MTU] = {0};

	/* No signalling mode: the message itself is the signal */
	if (channel_id != 0U || msg == NULL || (msg->size != 0U && msg->data == NULL)) {
		return -EINVAL;
	}
	if (msg->size > MBOX_MTU) {
		return -EMSGSIZE;
	}
	memcpy(buf, msg->data, msg->size);

	unsigned int key = irq_lock();

	if (!data->rd_empty) {
		irq_unlock(key);
		return -EBUSY;
	}
	data->rd_empty = false;
	sys_write32(sys_get_le32(&buf[0]), PIB_RD_MAILBOX(cfg->base));
	sys_write32(sys_get_le32(&buf[4]), PIB_RD_MAILBOX(cfg->base) + 4U);
	irq_unlock(key);
	return 0;
}

static int fx3_mbox_register_callback(const struct device *dev, mbox_channel_id_t channel_id,
				      mbox_callback_t cb, void *user_data)
{
	struct fx3_mbox_data *data = dev->data;

	if (channel_id != 0U) {
		return -EINVAL;
	}

	unsigned int key = irq_lock();

	data->cb = cb;
	data->user_data = user_data;
	irq_unlock(key);
	return 0;
}

static int fx3_mbox_mtu_get(const struct device *dev)
{
	ARG_UNUSED(dev);

	return MBOX_MTU;
}

static uint32_t fx3_mbox_max_channels_get(const struct device *dev)
{
	ARG_UNUSED(dev);

	return 1U;
}

static int fx3_mbox_set_enabled(const struct device *dev, mbox_channel_id_t channel_id,
				bool enabled)
{
	const struct fx3_mbox_config *cfg = dev->config;
	struct fx3_mbox_data *data = dev->data;

	if (channel_id != 0U) {
		return -EINVAL;
	}
	if (data->rx_enabled == enabled) {
		return -EALREADY;
	}
	data->rx_enabled = enabled;
	return fx3_gpif_set_pib_handler(cfg->gpif, fx3_mbox_mask(data), fx3_mbox_handler,
					(void *)dev);
}

static int fx3_mbox_init(const struct device *dev)
{
	const struct fx3_mbox_config *cfg = dev->config;
	struct fx3_mbox_data *data = dev->data;

	if (!device_is_ready(cfg->gpif)) {
		return -ENODEV;
	}

	/* The read mailbox is empty after reset; start from no events */
	data->rd_empty = true;
	sys_write32(FX3_GPIF_PIB_INTR_RD_MB_EMPTY | FX3_GPIF_PIB_INTR_WR_MB_FULL,
		    PIB_INTR(cfg->base));
	return fx3_gpif_set_pib_handler(cfg->gpif, fx3_mbox_mask(data), fx3_mbox_handler,
					(void *)dev);
}

static DEVICE_API(mbox, fx3_mbox_api) = {
	.send = fx3_mbox_send,
	.register_callback = fx3_mbox_register_callback,
	.mtu_get = fx3_mbox_mtu_get,
	.max_channels_get = fx3_mbox_max_channels_get,
	.set_enabled = fx3_mbox_set_enabled,
};

/* After the GPIF II driver, the parent: same level and priority, later in order */
#define FX3_MBOX_INIT(n)                                                                           \
	static const struct fx3_mbox_config fx3_mbox_cfg_##n = {                                   \
		.base = DT_REG_ADDR(DT_INST_PARENT(n)),                                            \
		.gpif = DEVICE_DT_GET(DT_INST_PARENT(n)),                                          \
	};                                                                                         \
	static struct fx3_mbox_data fx3_mbox_data_##n;                                             \
	DEVICE_DT_INST_DEFINE(n, fx3_mbox_init, NULL, &fx3_mbox_data_##n, &fx3_mbox_cfg_##n,       \
			      POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &fx3_mbox_api);

DT_INST_FOREACH_STATUS_OKAY(FX3_MBOX_INIT)
