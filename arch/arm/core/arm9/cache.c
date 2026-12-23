/*
 * Copyright 2023 NXP
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 *
 * ARM926EJ-S cache maintenance through CP15 (ARM926EJ-S TRM, ARM DDI 0198D):
 * - Table 2-18, c7 cache operations: c7,c5,0 invalidate the ICache; c7,c5,1
 *   invalidate an ICache line by MVA; c7,c6,0 / c7,c6,1 the same for the
 *   DCache; c7,c10,1 clean and c7,c14,1 clean and invalidate a DCache line by
 *   MVA; c7,c10,4 drain the write buffer.
 * - 2.3.8 test and clean: MRC p15, 0, r15, c7, c10, 3 (c7, c14, 3 to also
 *   invalidate) cleans dirty lines and sets Z once none is left; repeat until
 *   then.
 * - Table 4-1: with the ICache on and the MMU off, all instruction fetches
 *   are cacheable and flat mapped. The DCache needs the MMU (Table 4-3: M
 *   overrides C), so CPU_HAS_DCACHE comes with ARM9_FLAT_MMU.
 * - Control register c1: I bit 12 (ICache), C bit 2 (DCache).
 * Lines are 32 bytes (CONFIG_DCACHE_LINE_SIZE, CONFIG_ICACHE_LINE_SIZE).
 */

#include <zephyr/arch/cpu.h>
#include <zephyr/cache.h>
#include <zephyr/sys/util.h>

#define SCTLR_C BIT(2)
#define SCTLR_I BIT(12)

static ALWAYS_INLINE uint32_t sctlr_get(void)
{
	uint32_t v;

	__asm__ volatile("mrc p15, 0, %0, c1, c0, 0" : "=r"(v));
	return v;
}

static ALWAYS_INLINE void sctlr_set(uint32_t v)
{
	__asm__ volatile("mcr p15, 0, %0, c1, c0, 0" : : "r"(v) : "memory");
}

static ALWAYS_INLINE void drain_write_buffer(void)
{
	__asm__ volatile("mcr p15, 0, %0, c7, c10, 4" : : "r"(0) : "memory");
}

/* Apply @p op to every line touching [start, start + size). */
#define FOR_EACH_LINE(start, size, line, op)                                                       \
	do {                                                                                       \
		uintptr_t a_ = ROUND_DOWN((uintptr_t)(start), (line));                             \
		uintptr_t end_ = (uintptr_t)(start) + (size);                                      \
		for (; a_ < end_; a_ += (line)) {                                                  \
			__asm__ volatile(op : : "r"(a_) : "memory");                               \
		}                                                                                  \
	} while (false)

#ifdef CONFIG_DCACHE

void arch_dcache_enable(void)
{
	unsigned int key = arch_irq_lock();

	__asm__ volatile("mcr p15, 0, %0, c7, c6, 0" : : "r"(0) : "memory");
	sctlr_set(sctlr_get() | SCTLR_C);
	arch_irq_unlock(key);
}

void arch_dcache_disable(void)
{
	unsigned int key = arch_irq_lock();

	(void)arch_dcache_flush_and_invd_all();
	sctlr_set(sctlr_get() & ~SCTLR_C);
	arch_irq_unlock(key);
}

int arch_dcache_flush_all(void)
{
	__asm__ volatile("1: mrc p15, 0, r15, c7, c10, 3\n\t"
			 "bne 1b"
			 :
			 :
			 : "cc", "memory");
	drain_write_buffer();
	return 0;
}

int arch_dcache_invd_all(void)
{
	__asm__ volatile("mcr p15, 0, %0, c7, c6, 0" : : "r"(0) : "memory");
	return 0;
}

int arch_dcache_flush_and_invd_all(void)
{
	__asm__ volatile("1: mrc p15, 0, r15, c7, c14, 3\n\t"
			 "bne 1b"
			 :
			 :
			 : "cc", "memory");
	drain_write_buffer();
	return 0;
}

int arch_dcache_flush_range(void *start_addr, size_t size)
{
	FOR_EACH_LINE(start_addr, size, CONFIG_DCACHE_LINE_SIZE, "mcr p15, 0, %0, c7, c10, 1");
	drain_write_buffer();
	return 0;
}

int arch_dcache_invd_range(void *start_addr, size_t size)
{
	FOR_EACH_LINE(start_addr, size, CONFIG_DCACHE_LINE_SIZE, "mcr p15, 0, %0, c7, c6, 1");
	return 0;
}

int arch_dcache_flush_and_invd_range(void *start_addr, size_t size)
{
	FOR_EACH_LINE(start_addr, size, CONFIG_DCACHE_LINE_SIZE, "mcr p15, 0, %0, c7, c14, 1");
	drain_write_buffer();
	return 0;
}

#endif /* CONFIG_DCACHE */

#ifdef CONFIG_ICACHE

void arch_icache_enable(void)
{
	unsigned int key = arch_irq_lock();

	__asm__ volatile("mcr p15, 0, %0, c7, c5, 0" : : "r"(0) : "memory");
	sctlr_set(sctlr_get() | SCTLR_I);
	arch_irq_unlock(key);
}

void arch_icache_disable(void)
{
	unsigned int key = arch_irq_lock();

	sctlr_set(sctlr_get() & ~SCTLR_I);
	__asm__ volatile("mcr p15, 0, %0, c7, c5, 0" : : "r"(0) : "memory");
	arch_irq_unlock(key);
}

/* The ICache holds no dirty data: nothing to write back. */
int arch_icache_flush_all(void)
{
	return -ENOTSUP;
}

int arch_icache_invd_all(void)
{
	__asm__ volatile("mcr p15, 0, %0, c7, c5, 0" : : "r"(0) : "memory");
	return 0;
}

int arch_icache_flush_and_invd_all(void)
{
	return arch_icache_invd_all();
}

int arch_icache_flush_range(void *start_addr, size_t size)
{
	ARG_UNUSED(start_addr);
	ARG_UNUSED(size);

	return -ENOTSUP;
}

int arch_icache_invd_range(void *start_addr, size_t size)
{
	FOR_EACH_LINE(start_addr, size, CONFIG_ICACHE_LINE_SIZE, "mcr p15, 0, %0, c7, c5, 1");
	return 0;
}

int arch_icache_flush_and_invd_range(void *start_addr, size_t size)
{
	return arch_icache_invd_range(start_addr, size);
}

#endif /* CONFIG_ICACHE */

/* Called from z_prep_c, after the MMU is on: turn the caches on. */
void arch_cache_init(void)
{
#ifdef CONFIG_ICACHE
	arch_icache_enable();
#endif
#ifdef CONFIG_DCACHE
	arch_dcache_enable();
#endif
}
