/**
 * Copyright (c) 2023 Carlo Caione <ccaione@baylibre.com>
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef ZEPHYR_INCLUDE_ARCH_ARM_BARRIER_H_
#define ZEPHYR_INCLUDE_ARCH_ARM_BARRIER_H_

#ifndef ZEPHYR_INCLUDE_SYS_BARRIER_H_
#error Please include <zephyr/sys/barrier.h>
#endif

#if !defined(CONFIG_CPU_ARM9)
#include <cmsis_core.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

#if defined(CONFIG_CPU_ARM9)

/* ARMv5 has no DMB, DSB or ISB. On the ARM926EJ-S, draining the write buffer
 * (CP15 c7, c10, 4) waits for all outstanding writes, which serves as both
 * the memory and the synchronization barrier. The core has no instruction
 * prefetch that needs flushing beyond what a branch does, so the
 * instruction barrier is a compiler barrier only.
 */
static ALWAYS_INLINE void z_arm9_drain_write_buffer(void)
{
	__asm__ volatile("mcr p15, 0, %0, c7, c10, 4" : : "r"(0) : "memory");
}

static ALWAYS_INLINE void z_barrier_sync_synchronize(void)
{
	z_arm9_drain_write_buffer();
}

static ALWAYS_INLINE void z_barrier_dmem_fence_full(void)
{
	z_arm9_drain_write_buffer();
}

static ALWAYS_INLINE void z_barrier_dsync_fence_full(void)
{
	z_arm9_drain_write_buffer();
}

static ALWAYS_INLINE void z_barrier_isync_fence_full(void)
{
	__asm__ volatile("" : : : "memory");
}

#else /* !CONFIG_CPU_ARM9 */

static ALWAYS_INLINE void z_barrier_sync_synchronize(void)
{
	__sync_synchronize();
}

static ALWAYS_INLINE void z_barrier_dmem_fence_full(void)
{
	__DMB();
}

static ALWAYS_INLINE void z_barrier_dsync_fence_full(void)
{
	__DSB();
}

static ALWAYS_INLINE void z_barrier_isync_fence_full(void)
{
	__ISB();
}

#endif /* CONFIG_CPU_ARM9 */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_ARCH_ARM_BARRIER_H_ */
