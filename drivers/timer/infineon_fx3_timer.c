/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon EZ-USB FX3 system timer: GCTL watchdog timer 0, tickless.
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F):
 * - 2.3.1.11: the ARM926 has no timer of its own; GCTL provides two 32 kHz
 *   down-counters.
 * - 10.5.5 GCTL_WATCHDOG_CS: MODE0[1:0] (1 = interrupt when
 *   COUNTER & ~((~0) << BITS0) == 0), INTR0[2] (write 1 to clear),
 *   BITS0[7:3], INTR1[10], BACKUP_CLK[31] and BACKUP_DIVIDER[30:16]. With
 *   BACKUP_CLK set the timers run from the reference clock divided by
 *   (BACKUP_DIVIDER + 1) instead of the 32768 Hz CLKIN_32 input.
 * - 10.5.6 GCTL_WATCHDOG_TIMER0: the counter. It is only read here: writes
 *   need 100 us between them and must not repeat a value.
 *
 * The timer has no compare register: it can only interrupt when the low BITS0
 * bits of the counter become zero. To wait for a deadline, the driver picks the
 * largest BITS0 whose next such point is not after the deadline. That point
 * may come early; the interrupt then announces the ticks so far and the kernel
 * asks again for the rest, so the wakeups close in on the deadline.
 *
 * Without CONFIG_TICKLESS_KERNEL the kernel's tick count only moves when ticks
 * are announced, so the driver then always waits for the next tick instead of
 * the time it is asked for.
 *
 * Cycles are converted to ticks exactly, as cycles * TICKS_PER_SEC / hz with
 * hz = num / den, carrying the remainder, so a backup clock that is not an
 * integer frequency (19.2 MHz / 586 = 32764.5 Hz) does not drift.
 */

#define DT_DRV_COMPAT infineon_fx3_timer

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/irq.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <zephyr/drivers/timer/system_timer.h>

#define TIMER_CS       (DT_INST_REG_ADDR(0) + 0x0U)
#define TIMER_COUNTER  (DT_INST_REG_ADDR(0) + 0x4U)
#define TIMER_IRQ      DT_INST_IRQN(0)
#define TIMER_IRQ_PRIO DT_INST_IRQ(0, priority)
#define REF_CLOCK_HZ   DT_INST_PROP_BY_PHANDLE(0, clocks, clock_frequency)
#define CLKIN_32_HZ    32768U

#define CS_MODE0_MASK          GENMASK(1, 0)
#define CS_MODE0_INTERRUPT     1U
#define CS_INTR0               BIT(2)
#define CS_BITS0_MASK          GENMASK(7, 3)
#define CS_BITS0(n)            FIELD_PREP(CS_BITS0_MASK, (n))
#define CS_INTR1               BIT(10)
#define CS_BACKUP_DIVIDER_MASK GENMASK(30, 16)
#define CS_BACKUP_CLK          BIT(31)

/* The tick interrupt, for tests/kernel/context. */
const int32_t z_sys_timer_irq_for_test = TIMER_IRQ;

/* Longest single wait, in counts: keeps every cycle delta well inside 32 bits. */
#define MAX_BITS   30U
#define MAX_CYCLES BIT(MAX_BITS)
/*
 * An interrupt point closer than this passes while it is being armed: a
 * change to GCTL_WATCHDOG_CS takes effect in the 32 kHz domain only some
 * counts later. Measured on a CYUSB3KIT-003, with BITS0 = 0 the first
 * interrupt comes 5 counts after the write, and points 2 counts away are
 * missed.
 */
#define MIN_LEAD   5U

/* Clock: hz = num / den. Ticks per cycle: tick_k / num. */
static uint32_t clk_num;
static uint64_t tick_k;

static uint32_t last_cycle; /* cycle count at the last announcement */
static uint64_t frac;       /* part tick carried over, in units of 1 / clk_num */

static inline uint32_t counter_up(void)
{
	/* The counter counts down; invert it to count up. */
	return ~sys_read32(TIMER_COUNTER);
}

/* Elapsed time since the last announcement, in units of 1 / clk_num ticks. */
static uint64_t elapsed_frac(uint32_t now)
{
	return frac + (uint64_t)(now - last_cycle) * tick_k;
}

/* Interrupt at the latest counter point that is at most @p cycles away. */
static void arm(uint64_t cycles)
{
	uint32_t count = sys_read32(TIMER_COUNTER);
	uint32_t bits = 1U;

	cycles = MIN(cycles, MAX_CYCLES);

	/* Counting down, the next point with the low n bits zero is count mod 2^n away. */
	for (uint32_t n = MAX_BITS; n > 1U; n--) {
		uint32_t dist = count & BIT_MASK(n);

		if (dist >= MIN_LEAD && dist <= cycles) {
			bits = n;
			break;
		}
	}

	/*
	 * Otherwise bits == 1: an interrupt every second count, as soon as
	 * possible. bits == 0 is not used: its condition is always true, and the
	 * timer then interrupts only once after the CS write that sets it, so a
	 * second identical write (as from two re-arms in a row) gets none.
	 */
	uint32_t cs = sys_read32(TIMER_CS) & ~(CS_MODE0_MASK | CS_BITS0_MASK | CS_INTR1);

	sys_write32(cs | CS_MODE0_INTERRUPT | CS_BITS0(bits) | CS_INTR0, TIMER_CS);
}

uint32_t sys_clock_cycle_get_32(void)
{
	return counter_up();
}

sys_clock_ticks_t sys_clock_elapsed(void)
{
	return (sys_clock_ticks_t)(elapsed_frac(counter_up()) / clk_num);
}

/* Interrupt in time to announce the tick @p ticks ticks after the last announced one. */
static void arm_ticks(sys_clock_ticks_t ticks)
{
	uint32_t now = counter_up();
	uint64_t pos = elapsed_frac(now);
	uint64_t target = (pos / clk_num + (uint64_t)ticks) * clk_num;
	uint64_t cycles = (target > pos) ? DIV_ROUND_UP(target - pos, tick_k) : 0U;

	arm(cycles);
}

void sys_clock_set_timeout(sys_clock_ticks_t ticks, bool idle)
{
	ARG_UNUSED(idle);

	arm_ticks(IS_ENABLED(CONFIG_TICKLESS_KERNEL) ? ticks : 1);
}

void sys_clock_no_timeout(void)
{
	if (IS_ENABLED(CONFIG_TICKLESS_KERNEL)) {
		arm(MAX_CYCLES);
	} else {
		arm_ticks(1);
	}
}

static void fx3_timer_isr(const void *arg)
{
	ARG_UNUSED(arg);

	k_spinlock_key_t key = sys_clock_lock();
	uint32_t now = counter_up();
	uint64_t pos = elapsed_frac(now);
	uint64_t ticks = pos / clk_num;

	frac = pos % clk_num;
	last_cycle = now;

	/* Acknowledges INTR0; the kernel re-arms through sys_clock_set_timeout(). */
	sys_clock_no_timeout();
	sys_clock_announce_locked((sys_clock_ticks_t)ticks, key);
}

static int sys_clock_driver_init(void)
{
	uint32_t cs = sys_read32(TIMER_CS);
	uint32_t den = 1U;

	if ((cs & CS_BACKUP_CLK) != 0U) {
		clk_num = REF_CLOCK_HZ;
		den = FIELD_GET(CS_BACKUP_DIVIDER_MASK, cs) + 1U;
	} else {
		clk_num = CLKIN_32_HZ;
	}
	tick_k = (uint64_t)CONFIG_SYS_CLOCK_TICKS_PER_SEC * den;
	z_sys_clock_hw_cycles_per_sec_set((clk_num + den / 2U) / den);

	last_cycle = counter_up();
	frac = 0U;

	IRQ_CONNECT(TIMER_IRQ, TIMER_IRQ_PRIO, fx3_timer_isr, NULL, 0);
	sys_clock_no_timeout();
	irq_enable(TIMER_IRQ);

	return 0;
}

SYS_INIT(sys_clock_driver_init, PRE_KERNEL_2, CONFIG_SYSTEM_CLOCK_INIT_PRIORITY);
