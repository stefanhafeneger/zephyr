/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_PINCTRL_INFINEON_FX3_PINCTRL_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_PINCTRL_INFINEON_FX3_PINCTRL_H_

/*
 * Serial peripheral functions of the EZ-USB FX3 pins GPIO46-57
 * (FX3 datasheet 001-52136, Table 7).
 */
#define FX3_FUNC_UART_RTS 1
#define FX3_FUNC_UART_CTS 2
#define FX3_FUNC_UART_TX  3
#define FX3_FUNC_UART_RX  4
#define FX3_FUNC_SPI_SCK  5
#define FX3_FUNC_SPI_SSN  6
#define FX3_FUNC_SPI_MISO 7
#define FX3_FUNC_SPI_MOSI 8
#define FX3_FUNC_I2S_CLK  9
#define FX3_FUNC_I2S_SD   10
#define FX3_FUNC_I2S_WS   11
#define FX3_FUNC_I2S_MCLK 12

/*
 * GPIF II function of a pin (datasheet Table 7, "GPIF II" column): PIB_DQ0-15
 * on GPIO0-15, PIB_CLK on GPIO16, PIB_CTL0-12 on GPIO17-29, PIB_DQ16-27 on
 * GPIO33-44 and PIB_DQ28-31 on GPIO46-49.
 */
#define FX3_FUNC_GPIF 13

/** Pin @p gpio (GPIO number) with function @p func (FX3_FUNC_*). */
#define FX3_PINMUX(gpio, func) (((gpio) << 8) | (func))

#define FX3_PINMUX_GPIO(pinmux) (((pinmux) >> 8) & 0xFF)
#define FX3_PINMUX_FUNC(pinmux) ((pinmux) & 0xFF)

#endif /* ZEPHYR_INCLUDE_DT_BINDINGS_PINCTRL_INFINEON_FX3_PINCTRL_H_ */
