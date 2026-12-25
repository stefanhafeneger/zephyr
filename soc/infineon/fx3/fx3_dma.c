/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/* EZ-USB FX3 DMA descriptor allocator and socket helpers; see fx3_dma.h. */

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include "fx3_dma.h"

#define DSCR_WORDS DIV_ROUND_UP(FX3_DMA_DSCR_LAST + 1U, 32U)

static uint32_t dscr_used[DSCR_WORDS];
static struct k_spinlock dscr_lock;

int fx3_dma_dscr_alloc(uint16_t *num)
{
	k_spinlock_key_t key = k_spin_lock(&dscr_lock);

	for (uint32_t n = FX3_DMA_DSCR_FIRST; n <= FX3_DMA_DSCR_LAST; n++) {
		if ((dscr_used[n / 32U] & BIT(n % 32U)) == 0U) {
			dscr_used[n / 32U] |= BIT(n % 32U);
			k_spin_unlock(&dscr_lock, key);

			struct fx3_dma_dscr *d = fx3_dma_dscr_get(n);

			d->buffer = 0U;
			d->sync = 0U;
			d->chain = FX3_DMA_CHAIN(FX3_DMA_DSCR_NONE, FX3_DMA_DSCR_NONE);
			d->size = 0U;
			*num = (uint16_t)n;
			return 0;
		}
	}

	k_spin_unlock(&dscr_lock, key);
	return -ENOMEM;
}

void fx3_dma_dscr_free(uint16_t num)
{
	if (num < FX3_DMA_DSCR_FIRST || num > FX3_DMA_DSCR_LAST) {
		return;
	}

	k_spinlock_key_t key = k_spin_lock(&dscr_lock);

	dscr_used[num / 32U] &= ~BIT(num % 32U);
	k_spin_unlock(&dscr_lock, key);
}

int fx3_dma_sck_disable(uintptr_t sck_base)
{
	uintptr_t st = sck_base + FX3_SCK_STATUS;

	sys_write32(sys_read32(st) & ~(FX3_SCK_STATUS_GO_ENABLE | FX3_SCK_STATUS_WRAPUP), st);
	for (int i = 0; i < 1000; i++) {
		if ((sys_read32(st) & FX3_SCK_STATUS_ENABLED) == 0U) {
			return 0;
		}
		k_busy_wait(1);
	}
	return -ETIMEDOUT;
}
