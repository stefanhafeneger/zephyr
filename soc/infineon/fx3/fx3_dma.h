/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * EZ-USB FX3 DMA fabric: descriptors and socket registers, shared by the
 * serial-peripheral DMA driver and (later) the USB device controller.
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F):
 * - 5.5.3: descriptors are 16-byte records in system RAM; descriptor n is
 *   at 0x40000000 + 16 * n, the first usable one is 1 (0x40000010). The
 *   devicetree keeps 0x40000000-0x40002FFF out of Zephyr's RAM for them.
 * - 10.25: each adapter's socket registers, 0x80 apart; 10.25.7-10 the
 *   descriptor fields, 10.25.11 EVENT.
 * - Table 5-2: IP numbers (LPP 0x00, PIB 0x01, UIB 0x03, UIBIN 0x04,
 *   CPU 0x3F) and the fixed socket assignments.
 */

#ifndef ZEPHYR_SOC_INFINEON_FX3_DMA_H_
#define ZEPHYR_SOC_INFINEON_FX3_DMA_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/cache.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/util.h>

/* IP numbers (Table 5-2). */
#define FX3_DMA_IP_LPP   0x00U
#define FX3_DMA_IP_PIB   0x01U
#define FX3_DMA_IP_UIB   0x03U
#define FX3_DMA_IP_UIBIN 0x04U
#define FX3_DMA_IP_CPU   0x3FU

/* Descriptor: 10.25.7-10. */
struct fx3_dma_dscr {
	volatile uint32_t buffer;
	volatile uint32_t sync;
	volatile uint32_t chain;
	volatile uint32_t size;
};

#define FX3_DMA_DSCR_BASE  0x40000000U
#define FX3_DMA_DSCR_FIRST 1U
#define FX3_DMA_DSCR_LAST  767U /* 0x40002FF0, the end of the reserved area */
#define FX3_DMA_DSCR_NONE  0xFFFFU

/* DSCR_SYNC */
#define FX3_DMA_SYNC_EN_PROD_INT   BIT(31)
#define FX3_DMA_SYNC_EN_PROD_EVENT BIT(30)
#define FX3_DMA_SYNC_PROD(ip, sck) (((uint32_t)(ip) << 24) | ((uint32_t)(sck) << 16))
#define FX3_DMA_SYNC_EN_CONS_INT   BIT(15)
#define FX3_DMA_SYNC_EN_CONS_EVENT BIT(14)
#define FX3_DMA_SYNC_CONS(ip, sck) (((uint32_t)(ip) << 8) | (uint32_t)(sck))

/* DSCR_CHAIN: next descriptor for the producer (write) and consumer (read). */
#define FX3_DMA_CHAIN(wr_next, rd_next) (((uint32_t)(wr_next) << 16) | (uint32_t)(rd_next))

/* DSCR_SIZE */
#define FX3_DMA_SIZE_BYTE_COUNT  GENMASK(31, 16)
#define FX3_DMA_SIZE_BUFFER_SIZE GENMASK(15, 4) /* in 16-byte units */
#define FX3_DMA_SIZE_OCCUPIED    BIT(3)
#define FX3_DMA_SIZE_ERROR       BIT(2)
#define FX3_DMA_SIZE_EOP         BIT(1)
#define FX3_DMA_SIZE_MARKER      BIT(0)
#define FX3_DMA_BUFFER_MAX       0xFFF0U

/* Socket registers: 10.25, at adapter base + 0x80 * socket. */
#define FX3_SCK_DSCR      0x00U
#define FX3_SCK_SIZE      0x04U
#define FX3_SCK_COUNT     0x08U
#define FX3_SCK_STATUS    0x0CU
#define FX3_SCK_INTR      0x10U
#define FX3_SCK_INTR_MASK 0x14U
#define FX3_SCK_EVENT     0x7CU
#define FX3_SCK_STRIDE    0x80U

/* SCK_STATUS (10.25.4); reset value 0x04E00000. */
#define FX3_SCK_STATUS_GO_ENABLE      BIT(31)
#define FX3_SCK_STATUS_GO_SUSPEND     BIT(30)
#define FX3_SCK_STATUS_UNIT           BIT(29)
#define FX3_SCK_STATUS_WRAPUP         BIT(28)
#define FX3_SCK_STATUS_SUSP_TRANS     BIT(26)
#define FX3_SCK_STATUS_EN_CONS_EVENTS BIT(23)
#define FX3_SCK_STATUS_EN_PROD_EVENTS BIT(22)
#define FX3_SCK_STATUS_TRUNCATE       BIT(21)
#define FX3_SCK_STATUS_ENABLED        BIT(20)
#define FX3_SCK_STATUS_SUSPENDED      BIT(19)
#define FX3_SCK_STATUS_STATE          GENMASK(17, 15)
#define FX3_SCK_STATUS_DEFAULT        0x04E00000U

/* SCK_INTR / SCK_INTR_MASK (10.25.5/6); SCK_INTR is write 1 to clear. */
#define FX3_SCK_INTR_LAST_BUF      BIT(9)
#define FX3_SCK_INTR_PARTIAL_BUF   BIT(8)
#define FX3_SCK_INTR_TRANS_DONE    BIT(7)
#define FX3_SCK_INTR_ERROR         BIT(6)
#define FX3_SCK_INTR_SUSPEND       BIT(5)
#define FX3_SCK_INTR_STALL         BIT(4)
#define FX3_SCK_INTR_DSCR_NOT_AVL  BIT(3)
#define FX3_SCK_INTR_DSCR_IS_LOW   BIT(2)
#define FX3_SCK_INTR_CONSUME_EVENT BIT(1)
#define FX3_SCK_INTR_PRODUCE_EVENT BIT(0)
#define FX3_SCK_INTR_ALL           GENMASK(9, 0)

/* EVENT (10.25.11) */
#define FX3_SCK_EVENT_PRODUCE BIT(16)

/* Adapter global registers (10.26), at socket base + 0x7F00. */
#define FX3_DMA_GLOBAL_OFFSET   0x7F00U
#define FX3_DMA_GLOBAL_SCK_INTR 0x00U

/*
 * Pointer to descriptor num, for one access (a few field reads or writes).
 *
 * Descriptors are in write-back system RAM and the DMA fabric reads and
 * writes them behind the DCache, two to a 32-byte line. The DCache
 * allocates on read misses only, and a write miss is a buffered store to
 * memory (ARM DDI 0198D, 4.1 and Table 4-4). So the line is invalidated
 * before each access: CPU writes then go straight to memory, no
 * descriptor line is ever dirty, and a clean can never overwrite what the
 * fabric wrote to the other descriptor in the line; reads see memory.
 * Writes reach the fabric once the write buffer is drained
 * (fx3_dma_sync_for_device()). Use this for writes only; read with
 * fx3_dma_dscr_size(), which leaves no line in the cache, so that an
 * interrupt reading a descriptor cannot turn a writer's stores into cache
 * hits on the shared line.
 */
static inline struct fx3_dma_dscr *fx3_dma_dscr_get(uint16_t num)
{
	struct fx3_dma_dscr *d = (struct fx3_dma_dscr *)(FX3_DMA_DSCR_BASE + 16U * num);

	(void)sys_cache_data_invd_range(d, sizeof(*d));
	return d;
}

/* Read descriptor num's size word (10.25.10) from memory. */
static inline uint32_t fx3_dma_dscr_size(uint16_t num)
{
	struct fx3_dma_dscr *d = fx3_dma_dscr_get(num);
	uint32_t size = *(volatile uint32_t *)&d->size;

	(void)sys_cache_data_invd_range(d, sizeof(*d));
	return size;
}

/* Descriptor allocator over FX3_DMA_DSCR_FIRST..FX3_DMA_DSCR_LAST. */
int fx3_dma_dscr_alloc(uint16_t *num);
void fx3_dma_dscr_free(uint16_t num);

/*
 * Disable a socket (10.25.4 GO_ENABLE: clear it, then wait for ENABLED to
 * clear). Returns -ETIMEDOUT if the socket does not stop.
 */
int fx3_dma_sck_disable(uintptr_t sck_base);

/*
 * Make the CPU's earlier writes to descriptors and buffers visible to the
 * DMA fabric. With the MMU on, system RAM and MMIO are bufferable (C/B in
 * the FX3's translation table), so such writes can still be in the write
 * buffer when a socket is told to go; drain it first (c7, c10, 4).
 */
static inline void fx3_dma_sync_for_device(void)
{
	barrier_dsync_fence_full();
}

/* Signal a produce or consume event for descriptor num to a socket. */
static inline void fx3_dma_sck_event(uintptr_t sck_base, uint16_t num, bool produce)
{
	fx3_dma_sync_for_device();
	*(volatile uint32_t *)(sck_base + FX3_SCK_EVENT) =
		(produce ? FX3_SCK_EVENT_PRODUCE : 0U) | num;
}

#endif /* ZEPHYR_SOC_INFINEON_FX3_DMA_H_ */
