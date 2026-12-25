/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_CLOCK_INFINEON_FX3_CLOCK_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_CLOCK_INFINEON_FX3_CLOCK_H_

/* Clock identifiers for the infineon,fx3-clock controller (GCTL). */
#define FX3_CLK_GPIO_FAST 0 /* GCTL_GPIO_FAST_CLK */
#define FX3_CLK_UART      1 /* GCTL_UART_CORE_CLK, 16x the baud rate */
#define FX3_CLK_I2C       2 /* GCTL_I2C_CORE_CLK, 10x the bit rate */
#define FX3_CLK_SPI       3 /* GCTL_SPI_CORE_CLK, 2x the SPI clock */
#define FX3_CLK_I2S       4 /* GCTL_I2S_CORE_CLK, 4x the I2S bit clock */
/* Rates only (clock_control_get_rate): set through the controller node. */
#define FX3_CLK_SYS       5 /* sys_clk_pll, the PLL system clock */
#define FX3_CLK_CPU       6 /* CPU clock */
#define FX3_CLK_DMA       7 /* DMA bus clock */
#define FX3_CLK_MMIO      8 /* MMIO register bus clock */
#define FX3_CLK_PIB       9 /* GCTL_PIB_CORE_CLK, the GPIF II state machine clock */

#endif /* ZEPHYR_INCLUDE_DT_BINDINGS_CLOCK_INFINEON_FX3_CLOCK_H_ */
