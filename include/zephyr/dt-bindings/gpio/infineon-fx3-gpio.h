/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_GPIO_INFINEON_FX3_GPIO_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_GPIO_INFINEON_FX3_GPIO_H_

/**
 * @name Infineon EZ-USB FX3 GPIO drive strength flags
 *
 * Encoded in bits 8-10 of @ref gpio_dt_flags_t. The FX3 sets the drive
 * strength of GPIOs per I/O power domain (GCTL_DS, TRM 10.4.4), so the flag
 * applies to every GPIO in the pin's domain (VIO1: GPIO0-32, VIO2: 33-45,
 * VIO3: 46-52, VIO4: 53-57); the last pin configured wins. Without a flag
 * the domain's setting is left alone.
 * @{
 */

/** @cond INTERNAL_HIDDEN */
#define FX3_GPIO_DRIVE_POS  8
#define FX3_GPIO_DRIVE_MASK (0x7 << FX3_GPIO_DRIVE_POS)
/** @endcond */

/** Quarter drive strength */
#define FX3_GPIO_DRIVE_QUARTER       (1 << FX3_GPIO_DRIVE_POS)
/** Three-quarter drive strength */
#define FX3_GPIO_DRIVE_THREE_QUARTER (2 << FX3_GPIO_DRIVE_POS)
/** Half drive strength */
#define FX3_GPIO_DRIVE_HALF          (3 << FX3_GPIO_DRIVE_POS)
/** Full drive strength */
#define FX3_GPIO_DRIVE_FULL          (4 << FX3_GPIO_DRIVE_POS)

/** @} */

#endif /* ZEPHYR_INCLUDE_DT_BINDINGS_GPIO_INFINEON_FX3_GPIO_H_ */
