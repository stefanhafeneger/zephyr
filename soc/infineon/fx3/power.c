/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * EZ-USB FX3 suspend (L1) as PM_STATE_SUSPEND_TO_IDLE, and standby (L3) as
 * sys_poweroff().
 *
 * EZ-USB FX3 Technical Reference Manual (001-76074 Rev. *F):
 * - 2.3.1.10, 4.3.2: in suspend the CPU waits for an interrupt with its
 *   clock gated; all clocks but the 32 kHz standby clock are off; the CPU
 *   keeps its state and goes on after the wait once a wakeup source fires.
 * - Table 2-4: VIC line 0 (GCTL_CORE) is raised on wakeup.
 * - 10.5.1-10.5.3 GCTL_WAKEUP_EN, _POLARITY, _EVENT.
 * GCTL_CONTROL is not documented in the TRM; its bits are from the FX3
 * SDK's register header (gctlaon_regs.h): WAKEUP_CLK[4] (set by hardware
 * on wakeup from suspend, write 0 to clear), WAKEUP_CPU_INT[12] (enables
 * the wakeup interrupt to the CPU), NO_SBYWFI[15] (0: the clocks stop only
 * once the CPU waits for an interrupt), MAIN_CLOCK_EN[25] (write 0 to turn
 * the PLLs off; it stays 1 while wakeup events are pending). Its other
 * write-0-to-clear bits include HARD_RESET_N and CPU_RESET_N, so it is
 * only changed by read-modify-write.
 *
 * Suspend is an explicit state (pm_state_force()), not one the PM policy
 * picks: the watchdog timers, and with them the system timer, keep running
 * in suspend only with a 32 kHz clock on CLKIN_32 (FX3 SDK cyu3system.h,
 * CyU3PSysEnterSuspendMode). Without one (BACKUP_CLK set, as on the
 * CYUSB3KIT-003) the system timer stops: kernel time stands still while
 * suspended, and only the wakeup sources set with fx3_pm_wakeup_set() end
 * it. With none set, pm_state_set() returns at once. The state is in
 * cpu-power-states, as pm_state_force() needs, and locked out of the PM
 * policy at boot; a forced state bypasses the policy (pm_system_suspend()).
 *
 * Interrupts stay masked in the CPU: the wakeup interrupt ends the wait
 * without being taken (cpu_idle.c) and is cleared before returning.
 *
 * Standby (TRM 2.3.1.10, 4.3.2): the core power domain is switched off, so
 * the CPU, the peripherals and their registers, the ITCM and the caches
 * lose their state; the system RAM is kept. A wakeup restarts the CPU in
 * the boot ROM, which resumes at the address stored at 0x40000000 (the FX3
 * SDK stores its entry there with GCTL_CONTROL.WARM_BOOT[29] set,
 * CyU3PSysEnterStandbyMode). Measured on a CYUSB3KIT-003: the ROM did so
 * with WARM_BOOT clear as well, jumping to the entry it had stored there
 * when it loaded the image. Zephyr runs from RAM without a clean copy of
 * .data and cannot simply restart (that hung in the GPIO driver's init), so
 * sys_poweroff() stores the address of a stub that clears the wakeup
 * state and resets the device (HARD_RESET_N), so that a wakeup boots
 * afresh (I2C EEPROM, else USB), as the poweroff contract has it. Seen:
 * with WAKEUP_PWR left set, the boot ROM jumped to the stub again after
 * each reset, and the device never booted; a CPU-only reset (CPU_RESET_N)
 * booted but left the peripherals as standby left them. The boot ROM
 * clears the reset cause flags on a hard reset (see the hwinfo driver), so
 * the wakeup is not reported as a reset cause. The wakeup
 * sources are those of fx3_pm_wakeup_set(); the TRM marks the USB and PIB
 * command sources as not working from standby (10.5.1). MAIN_POWER_EN[26]
 * written 0 takes effect once the CPU waits for an interrupt, and stays 1
 * while wakeup events are pending (gctlaon_regs.h): then the device is
 * reset instead. FREEZE_IO[24] (hold the pin states in standby) is left
 * clear: it is cleared only by a pin, POR or watchdog reset
 * (gctlaon_regs.h), so the boot ROM would boot with frozen pins.
 */

#include <zephyr/kernel.h>
#include <zephyr/cache.h>
#include <zephyr/irq.h>
#include <zephyr/init.h>
#include <zephyr/pm/pm.h>
#include <zephyr/pm/policy.h>
#include <zephyr/sys/poweroff.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <fx3_pm.h>

#define GCTL_CONTROL      0xE0050000U
#define GCTL_WAKEUP_EN    0xE0050004U
#define GCTL_WAKEUP_EVENT 0xE005000CU

#define GCTL_WATCHDOG_CS 0xE0050014U

#define CTRL_STATUS         GENMASK(4, 0) /* POR, SW/WDT reset, WAKEUP_PWR/CLK */
#define CTRL_WAKEUP_CLK     BIT(4)
#define CTRL_WAKEUP_CPU_INT BIT(12)
#define CTRL_NO_SBYWFI      BIT(15)
#define CTRL_MAIN_CLOCK_EN  BIT(25)
#define CTRL_MAIN_POWER_EN  BIT(26)
#define CTRL_WARM_BOOT      BIT(29)
#define CTRL_HARD_RESET_N   BIT(31)

/* GCTL_WATCHDOG_CS (TRM 10.5.5): MODE0[1:0], MODE1[9:8] 3 = off; INTR0/1 W1C. */
#define WDT_CS_MODES_OFF (GENMASK(1, 0) | GENMASK(9, 8))
#define WDT_CS_INTRS     (BIT(2) | BIT(10))

#define GCTL_WAKEUP_POLARITY 0xE0050008U

#define GCTL_CORE_IRQ 0

#define BOOT_ROM_RESUME 0x40000000U /* entry the boot ROM resumes at */

static uint32_t wake_en;
static uint32_t wake_pol;

void fx3_pm_wakeup_set(uint32_t sources, uint32_t high)
{
	wake_en = sources;
	wake_pol = high & sources;
}

#ifdef CONFIG_PM
static uint32_t last_events;
static bool last_suspended;

uint32_t fx3_pm_wakeup_events(void)
{
	return last_events;
}

bool fx3_pm_suspended(void)
{
	return last_suspended;
}

static void suspend(void)
{
	uint32_t ctrl;

	last_suspended = false;
	last_events = 0U;
	if (wake_en == 0U) {
		return;
	}
	sys_write32(wake_pol, GCTL_WAKEUP_POLARITY);
	sys_write32(wake_en, GCTL_WAKEUP_EN);
	sys_write32(sys_read32(GCTL_WAKEUP_EVENT), GCTL_WAKEUP_EVENT);
	ctrl = sys_read32(GCTL_CONTROL);
	ctrl = (ctrl | CTRL_WAKEUP_CPU_INT) & ~CTRL_NO_SBYWFI;
	sys_write32(ctrl, GCTL_CONTROL);

	irq_enable(GCTL_CORE_IRQ);
	(void)sys_cache_data_flush_all();

	/* Takes effect when the CPU waits for an interrupt (NO_SBYWFI = 0). */
	sys_write32(ctrl & ~CTRL_MAIN_CLOCK_EN, GCTL_CONTROL);
	__asm__ volatile("mcr p15, 0, %0, c7, c10, 4\n\t" /* drain write buffer */
			 "mcr p15, 0, %0, c7, c0, 4"      /* wait for interrupt */
			 :
			 : "r"(0)
			 : "memory");

	ctrl = sys_read32(GCTL_CONTROL);
	last_suspended = (ctrl & CTRL_WAKEUP_CLK) != 0U;
	last_events = sys_read32(GCTL_WAKEUP_EVENT);

	/* Clear WAKEUP_CLK and the events, then drop the wakeup interrupt. */
	sys_write32(ctrl & ~CTRL_WAKEUP_CLK, GCTL_CONTROL);
	sys_write32(0U, GCTL_WAKEUP_EN);
	sys_write32(last_events, GCTL_WAKEUP_EVENT);
	irq_disable(GCTL_CORE_IRQ);
}

void pm_state_set(enum pm_state state, uint8_t substate_id)
{
	ARG_UNUSED(substate_id);

	if (state == PM_STATE_SUSPEND_TO_IDLE) {
		suspend();
	}
}

void pm_state_exit_post_ops(enum pm_state state, uint8_t substate_id)
{
	ARG_UNUSED(state);
	ARG_UNUSED(substate_id);
}

static int fx3_pm_init(void)
{
	pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_IDLE, PM_ALL_SUBSTATES);
	return 0;
}

SYS_INIT(fx3_pm_init, PRE_KERNEL_1, 0);
#endif /* CONFIG_PM */

#ifdef CONFIG_POWEROFF
/*
 * Run by the boot ROM on wakeup from standby, from RAM and without a stack:
 * disable and clear the wakeup events, then clear GCTL_CONTROL.WAKEUP_PWR
 * and HARD_RESET_N, keeping the other bits.
 */
static __attribute__((naked, used, noinline)) void standby_wakeup_reset(void)
{
	__asm__ volatile("ldr r0, =0xE0050000\n\t"
			 "mov r1, #0\n\t"
			 "str r1, [r0, #4]\n\t"  /* GCTL_WAKEUP_EN */
			 "ldr r1, [r0, #12]\n\t" /* GCTL_WAKEUP_EVENT, W1C */
			 "str r1, [r0, #12]\n\t"
			 "ldr r1, [r0]\n\t" /* GCTL_CONTROL */
			 "bic r1, r1, #0x80000000\n\t"
			 "bic r1, r1, #0x08\n\t"
			 "str r1, [r0]\n\t"
			 "1: b 1b\n\t"
			 ".ltorg");
}

FUNC_NORETURN void z_sys_poweroff(void)
{
	uint32_t ctrl;

	(void)irq_lock();
	for (unsigned int irq = 0; irq < CONFIG_NUM_IRQS; irq++) {
		irq_disable(irq);
	}
	/* The watchdog timers, with the system timer, would run on in standby. */
	sys_write32((sys_read32(GCTL_WATCHDOG_CS) & ~WDT_CS_INTRS) | WDT_CS_MODES_OFF,
		    GCTL_WATCHDOG_CS);

	sys_write32(wake_pol, GCTL_WAKEUP_POLARITY);
	sys_write32(wake_en, GCTL_WAKEUP_EN);
	sys_write32(sys_read32(GCTL_WAKEUP_EVENT), GCTL_WAKEUP_EVENT);

	/* Clear the reset causes, so that after the wakeup only WAKEUP_PWR is set. */
	ctrl = sys_read32(GCTL_CONTROL) & ~(CTRL_STATUS | CTRL_NO_SBYWFI | CTRL_WARM_BOOT);
	ctrl |= CTRL_WAKEUP_CPU_INT;
	sys_write32(ctrl, GCTL_CONTROL);

	sys_write32((uint32_t)(uintptr_t)standby_wakeup_reset, BOOT_ROM_RESUME);
	(void)sys_cache_data_flush_all();
	irq_enable(GCTL_CORE_IRQ);

	sys_write32(ctrl & ~CTRL_MAIN_POWER_EN, GCTL_CONTROL);
	if ((sys_read32(GCTL_CONTROL) & CTRL_MAIN_POWER_EN) != 0U) {
		/* A wakeup event is pending: what it would do, a fresh boot. */
		sys_write32(ctrl & ~CTRL_HARD_RESET_N, GCTL_CONTROL);
	}
	for (;;) {
		__asm__ volatile("mcr p15, 0, %0, c7, c10, 4\n\t" /* drain write buffer */
				 "mcr p15, 0, %0, c7, c0, 4"      /* wait for interrupt */
				 :
				 : "r"(0)
				 : "memory");
	}
}
#endif /* CONFIG_POWEROFF */
