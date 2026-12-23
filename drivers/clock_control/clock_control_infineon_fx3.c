/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon EZ-USB FX3 clock controller (GCTL clock registers).
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F):
 * - 10.4.11 GCTL_PLL_CFG: sys_clk_pll = reference clock * FBDIV[5:0];
 *   PLL_LOCK[19]. FBDIV 20 (384 MHz) after power up; the SDK sets 21
 *   (403.2 MHz) on request and waits for PLL_LOCK. Set once at boot here.
 * - 10.4.12 GCTL_CPU_CLK_CFG: MMIO_DIV[15:12] DMA_DIV[11:8] SRC[5:4]
 *   CPU_DIV[3:0], each divider DIV + 1 (2-16); the CPU clock divides the
 *   SRC prestage clock, the DMA and MMIO clocks divide the CPU clock, and
 *   MMIO_DIV + 1 must be a multiple of DMA_DIV + 1.
 * - 10.4.15 GCTL_GPIO_FAST_CLK: CLK_EN[31] SIMPLE[8:7] SRC[6:5] HALFDIV[4]
 *   DIV[3:0]. HALFDIV must not change once the clock was enabled.
 * - 10.4.17 GCTL_I2C_CORE_CLK: CLK_EN[31] SRC[14:13] HALFDIV[12] DIV[11:0].
 *   The I2C core runs at 10x the bit rate (8.2.1).
 * - 10.4.18 GCTL_UART_CORE_CLK: CLK_EN[31] SRC[18:17] HALFDIV[16] DIV[15:0].
 *   The UART samples at 16x the baud rate (8.7.1).
 * - 10.4.19 GCTL_SPI_CORE_CLK: same layout as the UART clock. The SPI core
 *   runs at 2x the SPI clock (SDK CyU3PSpiSetClock); its rate is rounded
 *   down so the bus never runs faster than requested.
 * - 10.4.20 GCTL_I2S_CORE_CLK: CLK_EN[31] MCLK_IN[30] SRC[17:16] HALFDIV[15]
 *   DIV[14:0]. The I2S core runs at 4x the bit clock (SDK CyU3PI2sSetConfig).
 *   MCLK_IN 0: I2S_MCLK is an output driven by this divider. MCLK_IN 1 (with
 *   the i2s-mclk-frequency property): I2S_MCLK is an external input. The
 *   TRM calls it the divider's input, but on hardware the core clock was
 *   I2S_MCLK itself whatever DIV held (DIV 1 and 3 gave the same frame
 *   rate), and the SDK (CyU3PI2sSetClock) writes a fixed DIV 1 for it; so
 *   does this driver, and the only rate is I2S_MCLK's. MCLK_IN must not
 *   change once CLK_EN was set without a reset of the device, so it is set
 *   once in init, with the clock off.
 * - 10.4.14 GCTL_PIB_CORE_CLK: CLK_EN[31] SRC[12:11] HALFDIV[10] DIV[9:0].
 *   It clocks the GPIF II state machine when it uses its internal clock,
 *   at most 100 MHz (7.4); the rate is rounded down. The TRM gives 2.5 to
 *   256.5 as the HALFDIV range although DIV reaches 1023, so HALFDIV is
 *   only used up to 256.5. The PIB block has its own power control
 *   (PIB_POWER), which its driver handles, not the LPP one.
 * - SRC selects sys_clk_pll divided by 16, 4, 2 or 1 (values 0-3); the divider
 *   is DIV + 1, plus 0.5 with HALFDIV.
 * - 10.5.5 GCTL_WATCHDOG_CS, 10.5.6 GCTL_WATCHDOG_TIMER0: the always-on
 *   watchdog timers (the system timer is timer 0) run from CLKIN_32 or,
 *   with BACKUP_CLK[31], from the reference clock divided by
 *   BACKUP_DIVIDER[30:16] + 1. The boot ROM sets the backup clock up after a
 *   power-on or RESET pin reset on a board without CLKIN_32 (as the
 *   CYUSB3KIT-003), but not after a HARD_RESET_N reset (seen: BACKUP_CLK
 *   clear afterwards, and the system timer and suspend misbehaved). So init
 *   sets it up itself unless the devicetree says a 32768 Hz clock is on
 *   CLKIN_32 (clkin32-connected): with BACKUP_CLK clear, it turns both
 *   timers off, writes BACKUP_DIVIDER for the nearest 32768 Hz together with
 *   BACKUP_CLK, then restores the timer modes. Measured after a hard reset:
 *   a timer running with BACKUP_CLK clear counted at the reference clock /
 *   (BACKUP_DIVIDER + 1), its reset value 1 (9.6 MHz); a divider written
 *   then did not take effect (gctlaon_regs.h: the divider must not change
 *   while the backup clock runs), but written with the timers off it did.
 *   The FX3 SDK (CyU3PDeviceInit) instead probes for CLKIN_32 by running
 *   timer 0, which starts that 9.6 MHz clock.
 *   Once BACKUP_CLK is set (by the ROM, BACKUP_DIVIDER 585: 32764.5 Hz from
 *   19.2 MHz), the clock cannot be changed: measured on a CYUSB3KIT-003,
 *   neither the procedure in gctlaon_regs.h (BACKUP_CLK = 0, wait, then the
 *   divider with BACKUP_CLK = 1), even with millisecond waits and both
 *   timers off, nor dividers of 600 or 1200 with BACKUP_CLK set or clear
 *   changed the rate. BACKUP_DIVIDER still reads back the value written,
 *   and the timer drivers take their rate from it, so init leaves a set
 *   BACKUP_CLK and its divider alone. The SDK does the same
 *   (CyU3PDeviceInit: "The bit cannot be cleared safely").
 * - 10.24.2 LPP_POWER: the low-performance peripheral block (UART, I2C, SPI,
 *   I2S) must be out of reset before any of them is used. It is released when
 *   the first of their clocks is enabled.
 */

#define DT_DRV_COMPAT infineon_fx3_clock

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/dt-bindings/clock/infineon_fx3_clock.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#define GCTL_BASE          DT_INST_REG_ADDR(0)
#define GCTL_PLL_CFG       (GCTL_BASE + 0x00U)
#define GCTL_CPU_CLK_CFG   (GCTL_BASE + 0x04U)
#define GCTL_GPIO_FAST_CLK (GCTL_BASE + 0x18U)
#define GCTL_PIB_CORE_CLK  (GCTL_BASE + 0x0CU)
#define GCTL_I2C_CORE_CLK  (GCTL_BASE + 0x20U)
#define GCTL_UART_CORE_CLK (GCTL_BASE + 0x24U)
#define GCTL_SPI_CORE_CLK  (GCTL_BASE + 0x2CU)
#define GCTL_I2S_CORE_CLK  (GCTL_BASE + 0x34U)
#define LPP_POWER          0xE0007F04U

#define REF_CLOCK_HZ DT_INST_PROP_BY_PHANDLE(0, clocks, clock_frequency)

/* Always-on watchdog timers (GCTL_AON, TRM 10.5.5, 10.5.6). */
#define GCTL_WATCHDOG_CS     0xE0050014U
#define GCTL_WATCHDOG_TIMER0 0xE0050018U
#define WDT_MODES_OFF        (GENMASK(1, 0) | GENMASK(9, 8)) /* MODE0, MODE1: 3 = off */
#define WDT_INTRS            (BIT(2) | BIT(10))              /* INTR0, INTR1: write 1 to clear */
#define WDT_BACKUP_DIV_MASK  GENMASK(30, 16)
#define WDT_BACKUP_CLK       BIT(31)
#define CLKIN_32_HZ          32768U
#define CLKIN_32_CONNECTED   DT_INST_PROP(0, clkin32_connected)

#define PLL_FBDIV_MASK GENMASK(5, 0)
#define PLL_LOCK       BIT(19)

#define CPU_MMIO_DIV GENMASK(15, 12)
#define CPU_DMA_DIV  GENMASK(11, 8)
#define CPU_SRC      GENMASK(5, 4)
#define CPU_DIV      GENMASK(3, 0)

#define SYS_HZ       DT_INST_PROP(0, system_clock_frequency)
#define CPU_DIVIDER  DT_INST_PROP(0, cpu_clock_divider)
#define DMA_DIVIDER  DT_INST_PROP(0, dma_clock_divider)
#define MMIO_DIVIDER DT_INST_PROP(0, mmio_clock_divider)
#define I2S_MCLK_HZ  DT_INST_PROP_OR(0, i2s_mclk_frequency, 0)
#define I2S_MCLK_IN  BIT(30)

BUILD_ASSERT(SYS_HZ % REF_CLOCK_HZ == 0 && SYS_HZ / REF_CLOCK_HZ <= 63,
	     "system-clock-frequency must be a multiple of the reference clock");
BUILD_ASSERT(IN_RANGE(CPU_DIVIDER, 2, 16) && IN_RANGE(DMA_DIVIDER, 2, 16) &&
		     IN_RANGE(MMIO_DIVIDER, 2, 16),
	     "clock dividers must be 2-16");
BUILD_ASSERT(MMIO_DIVIDER % DMA_DIVIDER == 0,
	     "mmio-clock-divider must be a multiple of dma-clock-divider");
#define CLK_EN BIT(31)

#define SRC_SYS16 0U
#define SRC_SYS   3U

#define FAST_SIMPLE_DIV16 FIELD_PREP(GENMASK(8, 7), 2U)
#define FAST_SRC(s)       FIELD_PREP(GENMASK(6, 5), (s))
#define FAST_DIV(d)       FIELD_PREP(GENMASK(3, 0), (d))
#define FAST_SRC_SYS2     2U

#define POWER_RESETN BIT(31)
#define POWER_ACTIVE BIT(0)

/* An LPP core clock: CLK_EN[31], SRC, HALFDIV and DIV (divider DIV + 1). */
struct lpp_clk {
	uint32_t reg;
	uint32_t src_mask;
	uint32_t halfdiv;
	uint32_t div_mask;
	bool not_faster;   /* round the rate down instead of to the nearest */
	bool not_lpp;      /* not in the LPP block: no LPP power-up */
	uint16_t half_max; /* largest divider HALFDIV may extend, 0 for any */
	uint32_t max_hz;   /* highest rate, 0 for no limit */
};

#define PIB_MAX_HZ MHZ(100)

static const struct lpp_clk lpp_clks[] = {
	[FX3_CLK_I2C] = {GCTL_I2C_CORE_CLK, GENMASK(14, 13), BIT(12), GENMASK(11, 0)},
	[FX3_CLK_UART] = {GCTL_UART_CORE_CLK, GENMASK(18, 17), BIT(16), GENMASK(15, 0)},
	[FX3_CLK_SPI] = {GCTL_SPI_CORE_CLK, GENMASK(18, 17), BIT(16), GENMASK(15, 0), true},
	[FX3_CLK_I2S] = {GCTL_I2S_CORE_CLK, GENMASK(17, 16), BIT(15), GENMASK(14, 0)},
	[FX3_CLK_PIB] = {GCTL_PIB_CORE_CLK, GENMASK(12, 11), BIT(10), GENMASK(9, 0), true, true,
			 256U, PIB_MAX_HZ},
};

static struct k_spinlock lock;

static const struct lpp_clk *lpp_clk_get(clock_control_subsys_t sys)
{
	uintptr_t id = (uintptr_t)sys;

	if (id >= ARRAY_SIZE(lpp_clks) || lpp_clks[id].reg == 0U) {
		return NULL;
	}
	return &lpp_clks[id];
}

static uint32_t sys_clk_pll_hz(void)
{
	return REF_CLOCK_HZ * FIELD_GET(PLL_FBDIV_MASK, sys_read32(GCTL_PLL_CFG));
}

/* Rate of prestage clock source @p src (0-3: sys_clk_pll / 16, 4, 2, 1). */
static uint32_t src_hz(uint32_t src)
{
	static const uint8_t shift[] = {4U, 2U, 1U, 0U};

	return sys_clk_pll_hz() >> shift[src];
}

/* True for the I2S core clock when it is the external I2S_MCLK. */
static bool i2s_mclk_in(const struct lpp_clk *c)
{
	return I2S_MCLK_HZ != 0 && c == &lpp_clks[FX3_CLK_I2S];
}

/* GCTL_I2S_CORE_CLK with an external MCLK, without CLK_EN (see above). */
#define I2S_MCLK_IN_CFG (I2S_MCLK_IN | FIELD_PREP(GENMASK(14, 0), 1U))

static void lpp_power_up(void)
{
	if ((sys_read32(LPP_POWER) & POWER_ACTIVE) != 0U) {
		return;
	}
	sys_write32(POWER_RESETN, LPP_POWER);
	while ((sys_read32(LPP_POWER) & POWER_ACTIVE) == 0U) {
	}
}

static int fx3_clock_on(const struct device *dev, clock_control_subsys_t sys)
{
	ARG_UNUSED(dev);

	const struct lpp_clk *c = lpp_clk_get(sys);
	k_spinlock_key_t key = k_spin_lock(&lock);
	int ret = 0;

	if (c != NULL) {
		if ((sys_read32(c->reg) & c->div_mask) == 0U) {
			ret = -EIO; /* no rate set: divide by 1 is illegal */
		} else {
			sys_write32(sys_read32(c->reg) | CLK_EN, c->reg);
			if (!c->not_lpp) {
				lpp_power_up();
			}
		}
		k_spin_unlock(&lock, key);
		return ret;
	}

	switch ((uintptr_t)sys) {
	case FX3_CLK_GPIO_FAST:
		/*
		 * The ROM bootloader may already run it; keep that setting, since
		 * HALFDIV must not change after the first enable. Otherwise:
		 * sys_clk_pll / 2 / 2, simple GPIOs at that / 16.
		 */
		if ((sys_read32(GCTL_GPIO_FAST_CLK) & CLK_EN) == 0U) {
			sys_write32(CLK_EN | FAST_SIMPLE_DIV16 | FAST_SRC(FAST_SRC_SYS2) |
					    FAST_DIV(1U),
				    GCTL_GPIO_FAST_CLK);
		}
		break;
	default:
		ret = -EINVAL;
	}

	k_spin_unlock(&lock, key);
	return ret;
}

static int fx3_clock_off(const struct device *dev, clock_control_subsys_t sys)
{
	ARG_UNUSED(dev);

	const struct lpp_clk *c = lpp_clk_get(sys);

	if (c != NULL) {
		k_spinlock_key_t key = k_spin_lock(&lock);

		sys_write32(sys_read32(c->reg) & ~CLK_EN, c->reg);
		k_spin_unlock(&lock, key);
		return 0;
	}
	/* The GPIO fast clock is shared by all GPIOs. */
	return ((uintptr_t)sys == FX3_CLK_GPIO_FAST) ? -ENOTSUP : -EINVAL;
}

static int fx3_clock_get_rate(const struct device *dev, clock_control_subsys_t sys, uint32_t *rate)
{
	ARG_UNUSED(dev);

	const struct lpp_clk *c = lpp_clk_get(sys);

	if (c != NULL && i2s_mclk_in(c)) {
		*rate = I2S_MCLK_HZ;
		return 0;
	}
	if (c != NULL) {
		uint32_t r = sys_read32(c->reg);
		uint32_t halves =
			2U * (FIELD_GET(c->div_mask, r) + 1U) + ((r & c->halfdiv) ? 1U : 0U);

		*rate = (uint32_t)(2ULL * src_hz(FIELD_GET(c->src_mask, r)) / halves);
		return 0;
	}

	switch ((uintptr_t)sys) {
	case FX3_CLK_SYS:
		*rate = sys_clk_pll_hz();
		return 0;
	case FX3_CLK_CPU:
	case FX3_CLK_DMA:
	case FX3_CLK_MMIO: {
		uint32_t r = sys_read32(GCTL_CPU_CLK_CFG);
		uint32_t cpu = src_hz(FIELD_GET(CPU_SRC, r)) / (FIELD_GET(CPU_DIV, r) + 1U);

		if ((uintptr_t)sys == FX3_CLK_CPU) {
			*rate = cpu;
		} else if ((uintptr_t)sys == FX3_CLK_DMA) {
			*rate = cpu / (FIELD_GET(CPU_DMA_DIV, r) + 1U);
		} else {
			*rate = cpu / (FIELD_GET(CPU_MMIO_DIV, r) + 1U);
		}
		return 0;
	}
	case FX3_CLK_GPIO_FAST: {
		uint32_t r = sys_read32(GCTL_GPIO_FAST_CLK);
		uint32_t halves =
			2U * (FIELD_GET(GENMASK(3, 0), r) + 1U) + ((r & BIT(4)) ? 1U : 0U);

		*rate = (uint32_t)(2ULL * src_hz(FIELD_GET(GENMASK(6, 5), r)) / halves);
		return 0;
	}
	default:
		return -EINVAL;
	}
}

/*
 * Set an LPP core clock to the rate closest to @p hz, from sys_clk_pll or, for
 * rates too low for its divider, from sys_clk_pll / 16.
 */
static int fx3_clock_set_rate(const struct device *dev, clock_control_subsys_t sys,
			      clock_control_subsys_rate_t rate)
{
	ARG_UNUSED(dev);

	const struct lpp_clk *c = lpp_clk_get(sys);
	uint32_t hz = (uint32_t)(uintptr_t)rate;

	if (c == NULL) {
		return ((uintptr_t)sys == FX3_CLK_GPIO_FAST) ? -ENOTSUP : -EINVAL;
	}
	if (hz == 0U) {
		return -EINVAL;
	}
	if (c->max_hz != 0U && hz > c->max_hz) {
		hz = c->max_hz;
	}

	uint32_t max_div = FIELD_GET(c->div_mask, c->div_mask) + 1U;
	uint32_t round = c->not_faster ? hz - 1U : hz / 2U;
	uint32_t src = SRC_SYS;
	/* Divider x 2: the 0.5 steps come from HALFDIV. */
	if (i2s_mclk_in(c)) {
		/* Not divided: the only rate is the external clock's. */
		return hz == I2S_MCLK_HZ ? 0 : -ENOTSUP;
	}

	uint64_t halves = (2ULL * src_hz(src) + round) / hz;

	if (halves / 2U > max_div) {
		src = SRC_SYS16;
		halves = (2ULL * src_hz(src) + round) / hz;
	}
	if (c->half_max != 0U && (halves & 1U) != 0U && halves / 2U > c->half_max) {
		/* Beyond the HALFDIV range: the next whole divider, a slower clock. */
		halves++;
	}
	if (halves < 4U || halves / 2U > max_div) {
		return -ENOTSUP;
	}

	k_spinlock_key_t key = k_spin_lock(&lock);
	uint32_t en = sys_read32(c->reg) & CLK_EN;
	uint32_t val = FIELD_PREP(c->src_mask, src) | ((halves & 1U) ? c->halfdiv : 0U) |
		       FIELD_PREP(c->div_mask, halves / 2U - 1U);

	/* Change the divider with the clock stopped. */
	sys_write32(val, c->reg);
	sys_write32(val | en, c->reg);
	k_spin_unlock(&lock, key);

	return 0;
}

static DEVICE_API(clock_control, fx3_clock_api) = {
	.on = fx3_clock_on,
	.off = fx3_clock_off,
	.get_rate = fx3_clock_get_rate,
	.set_rate = fx3_clock_set_rate,
};

/*
 * Wait at least @p us microseconds before the system timer runs: each MMIO
 * read takes at least one cycle of the MMIO clock, at most 100 MHz.
 */
static void early_wait_us(uint32_t us)
{
	for (uint32_t i = 0; i < 100U * us; i++) {
		(void)sys_read32(GCTL_PLL_CFG);
	}
}

static void backup_clock_init(void)
{
	uint32_t cs = sys_read32(GCTL_WATCHDOG_CS) & ~WDT_INTRS;

	if (CLKIN_32_CONNECTED || (cs & WDT_BACKUP_CLK) != 0U) {
		return;
	}

	uint32_t divider = (REF_CLOCK_HZ + CLKIN_32_HZ / 2U) / CLKIN_32_HZ - 1U;
	uint32_t off = cs | WDT_MODES_OFF;

	/* Both timers off, then the divider and BACKUP_CLK in one write. */
	sys_write32(off, GCTL_WATCHDOG_CS);
	early_wait_us(100);
	off = (off & ~WDT_BACKUP_DIV_MASK) | FIELD_PREP(WDT_BACKUP_DIV_MASK, divider);
	sys_write32(off | WDT_BACKUP_CLK, GCTL_WATCHDOG_CS);
	early_wait_us(100);
	sys_write32((off | WDT_BACKUP_CLK) & ~(WDT_MODES_OFF & ~cs), GCTL_WATCHDOG_CS);
}

/*
 * Set the bus dividers, then the PLL, as the SDK's device init does; the
 * waits around the PLL change are the SDK's. This runs before any
 * peripheral clock is set up, so every rate derives from the new PLL.
 */
static int fx3_clock_init(const struct device *dev)
{
	ARG_UNUSED(dev);

	uint32_t fbdiv = SYS_HZ / REF_CLOCK_HZ;

	sys_write32(FIELD_PREP(CPU_MMIO_DIV, MMIO_DIVIDER - 1U) |
			    FIELD_PREP(CPU_DMA_DIV, DMA_DIVIDER - 1U) |
			    FIELD_PREP(CPU_SRC, SRC_SYS) | FIELD_PREP(CPU_DIV, CPU_DIVIDER - 1U),
		    GCTL_CPU_CLK_CFG);
	(void)sys_read32(GCTL_CPU_CLK_CFG);
	early_wait_us(10);

	if (FIELD_GET(PLL_FBDIV_MASK, sys_read32(GCTL_PLL_CFG)) != fbdiv) {
		sys_write32((sys_read32(GCTL_PLL_CFG) & ~PLL_FBDIV_MASK) | fbdiv, GCTL_PLL_CFG);
		early_wait_us(100);
		while ((sys_read32(GCTL_PLL_CFG) & PLL_LOCK) == 0U) {
		}
		early_wait_us(100);
	}

	backup_clock_init();

	if (I2S_MCLK_HZ != 0) {
		/* I2S_MCLK as the core clock, set with the clock off. */
		sys_write32(sys_read32(GCTL_I2S_CORE_CLK) & ~CLK_EN, GCTL_I2S_CORE_CLK);
		sys_write32(I2S_MCLK_IN_CFG, GCTL_I2S_CORE_CLK);
	}
	return 0;
}

DEVICE_DT_INST_DEFINE(0, fx3_clock_init, NULL, NULL, NULL, PRE_KERNEL_1,
		      CONFIG_CLOCK_CONTROL_INIT_PRIORITY, &fx3_clock_api);
