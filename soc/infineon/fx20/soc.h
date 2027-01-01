/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_SOC_INFINEON_FX20_SOC_H_
#define ZEPHYR_SOC_INFINEON_FX20_SOC_H_

#ifndef _ASMLANGUAGE
#include <stdbool.h>
#include <stdint.h>

#include <cy_device_headers.h>

/* The 1 MB of buffer RAM of the SuperSpeed and sensor interface ports */
#define FX20_BUFFER_RAM_BASE 0x1c000000U
#define FX20_BUFFER_RAM_SIZE 0x100000U

static inline bool fx20_in_buffer_ram(const void *const ptr)
{
	return (uintptr_t)ptr - FX20_BUFFER_RAM_BASE < FX20_BUFFER_RAM_SIZE;
}

/* The Cortex-M4 reads the buffer RAM through a cache, which a DMA's writes pass by */
static inline void fx20_evict_read_cache(void)
{
	MAIN_REG->CTRL |= MAIN_REG_CTRL_EVICT_FAST_AHB_RD_CACHE_Msk;
	while ((MAIN_REG->CTRL & MAIN_REG_CTRL_EVICT_FAST_AHB_RD_CACHE_Msk) != 0U) {
	}
}
#endif

#endif /* ZEPHYR_SOC_INFINEON_FX20_SOC_H_ */
