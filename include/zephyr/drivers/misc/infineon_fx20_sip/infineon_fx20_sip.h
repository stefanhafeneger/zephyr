/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Infineon EZ-USB FX20 sensor interface port
 *
 * The LVDS/LVCMOS interface: two ports, each with a GPIF III state machine,
 * which move data between the pins and DMA sockets. An application loads a
 * port with the PHY settings and state machine in the form Infineon's tools
 * generate them (cy_stc_lvds_config_t), enables the link, gives the data
 * threads their sockets and starts the machines. A socket fills buffers in
 * the buffer RAM (fx20_sip_rx_start()) or empties them (fx20_sip_tx_start()).
 *
 * Buffers must lie in the buffer RAM, such as in the hbw_app_sram region,
 * from where USB transfers also leave without being copied.
 *
 * Functions of Infineon's library for the interface may be used beside these,
 * on LVDSSS_LVDS: for metadata, clocks or link training. Its custom LVDS
 * training is not built in.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_MISC_INFINEON_FX20_SIP_H_
#define ZEPHYR_INCLUDE_DRIVERS_MISC_INFINEON_FX20_SIP_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>

#include <cy_lvds.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Ports, data threads and sockets of the interface */
#define FX20_SIP_PORTS   2U
#define FX20_SIP_THREADS 4U
#define FX20_SIP_SOCKETS 32U

/** The most one buffer holds; buffer sizes are multiples of 32 */
#define FX20_SIP_MAX_SIZE 0xfc00U

/** What fx20_sip_set_event_callback() reports */
enum fx20_sip_event {
	/** A state machine raised its interrupt; index is the port */
	FX20_SIP_EVT_GPIF,
	/** A state machine failed; index is the port, code a cy_en_lvds_gpif_error_t */
	FX20_SIP_EVT_GPIF_ERROR,
	/** A data thread failed; index is the thread, code a cy_en_lvds_gpif_thread_error_t */
	FX20_SIP_EVT_THREAD_ERROR,
	/** A PHY event; index is the port, code a cy_en_lvds_phy_events_t */
	FX20_SIP_EVT_PHY,
	/** A socket's DMA failed; index is the socket */
	FX20_SIP_EVT_DMA_ERROR,
};

/** Called from interrupt handlers */
typedef void (*fx20_sip_event_cb_t)(const struct device *dev, enum fx20_sip_event event,
				    uint8_t index, uint32_t code, void *user_data);

/**
 * A buffer the socket filled, with len bytes; end if the interface closed it
 * as the last one of a packet. It stays the caller's until fx20_sip_rx_release().
 * Called from the DMA's interrupt handler.
 */
typedef void (*fx20_sip_rx_cb_t)(const struct device *dev, uint8_t socket, uint8_t *data,
				 uint32_t len, bool end, void *user_data);

/** A buffer the socket has emptied; called from the DMA's interrupt handler */
typedef void (*fx20_sip_tx_cb_t)(const struct device *dev, uint8_t socket, const uint8_t *data,
				 void *user_data);

/**
 * Load a port's PHY settings and state machine. The link must not be enabled:
 * to use both ports, load both before fx20_sip_enable().
 *
 * @retval 0 on success
 * @retval -EBUSY the link is enabled
 * @retval -EIO the library rejected the configuration
 */
int fx20_sip_load(const struct device *dev, uint8_t port, const cy_stc_lvds_config_t *config);

/**
 * Stop a port's state machine and shut the port down; the last one ends the
 * link. A receiving socket of the port that is still in use is stopped as by
 * fx20_sip_socket_stop(), which still has to be called to give it up.
 */
int fx20_sip_unload(const struct device *dev, uint8_t port);

/**
 * Enable the link of the loaded ports: before setting up threads, training and
 * starting.
 */
int fx20_sip_enable(const struct device *dev);

/**
 * Connect a data thread to a socket, before that socket is started.
 *
 * @param flag_on_data the thread's flag follows the data rather than the buffer
 * @param watermark, burst as the state machine's design wants them
 */
int fx20_sip_thread_config(const struct device *dev, uint8_t thread, uint8_t socket,
			   bool flag_on_data, uint16_t watermark, uint8_t burst);

/** Start a port's state machine in a state, with the given early outputs */
int fx20_sip_start(const struct device *dev, uint8_t port, uint8_t state, uint8_t alpha);

/** Stop a port's state machine; fx20_sip_start() starts it again */
int fx20_sip_stop(const struct device *dev, uint8_t port);

/**
 * Set or clear the CPU's input to a port's state machine (the "firmware
 * trigger" lambda). It is clear after fx20_sip_load().
 */
int fx20_sip_set_cpu_lambda(const struct device *dev, uint8_t port, bool value);

void fx20_sip_set_event_callback(const struct device *dev, fx20_sip_event_cb_t cb, void *user_data);

/**
 * Let a socket fill count buffers of size bytes at mem, one after the other,
 * waiting while the next one has not been released.
 *
 * After fx20_sip_socket_stop() a socket can be started again at once. The stream
 * is taken up wherever the source is by then; PKTEND at the end of each packet
 * brings the buffers in step with the source's again.
 *
 * @param mem 16-byte aligned, count * size bytes of buffer RAM
 * @retval -EINVAL a bad socket, buffer or count
 * @retval -EBUSY the socket is in use
 * @retval -ENOMEM all channels are in use
 */
int fx20_sip_rx_start(const struct device *dev, uint8_t socket, uint8_t *mem, uint32_t size,
		      uint32_t count, fx20_sip_rx_cb_t cb, void *user_data);

/**
 * Give the socket back the buffer it filled longest ago.
 *
 * @retval -ENOENT the caller holds none
 */
int fx20_sip_rx_release(const struct device *dev, uint8_t socket);

/** Use a socket for sending; cb hears of each buffer sent */
int fx20_sip_tx_start(const struct device *dev, uint8_t socket, fx20_sip_tx_cb_t cb,
		      void *user_data);

/**
 * Queue len bytes for a socket set up with fx20_sip_tx_start().
 *
 * @param data 16-byte aligned, in the buffer RAM, left alone until reported sent
 * @retval -EAGAIN the queue is full
 */
int fx20_sip_tx(const struct device *dev, uint8_t socket, const uint8_t *data, uint32_t len);

/**
 * Stop a socket, receiving or sending, and forget its buffers.
 *
 * With a receiving socket the buffer being filled is dropped, and the threads
 * connected to it are turned off until it starts again. The port's state machine
 * is stopped meanwhile and started again in the state fx20_sip_start() gave it,
 * so the source may keep sending. Not so while a socket of the port is set up
 * for sending: stop the source first then, or data arriving during the stop can
 * spoil the next stream.
 *
 * Let a sending socket empty first: cut off in the middle of a buffer, its DMA
 * adapter sends nothing more until the chip is reset. While a port is loaded, a
 * socket with buffers still queued is therefore not stopped. Where the state
 * machine will never take them, unload the ports first.
 *
 * @retval -ENOENT the socket is not in use
 * @retval -EBUSY buffers are still queued for sending and a port is loaded
 */
int fx20_sip_socket_stop(const struct device *dev, uint8_t socket);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_MISC_INFINEON_FX20_SIP_H_ */
