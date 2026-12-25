/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Header file for the Infineon EZ-USB FX3 PWM driver
 * @ingroup pwm_infineon_fx3_interface
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_PWM_PWM_INFINEON_FX3_H_
#define ZEPHYR_INCLUDE_DRIVERS_PWM_PWM_INFINEON_FX3_H_

/**
 * @defgroup pwm_infineon_fx3_interface Infineon EZ-USB FX3
 * @ingroup pwm_interface_ext
 * @brief PWM on the Infineon EZ-USB FX3 complex GPIOs
 * @{
 */

/**
 * @name Custom PWM flags for the FX3
 * These flags go in the upper 8 bits of pwm_flags_t, and turn
 * @ref pwm_set_cycles into a single period of @p period_cycles, starting at
 * once, that holds one pulse of @p pulse_cycles (at least 1) at the active
 * level. After the pulse the pin stays at the inactive level.
 * A later call replaces a pulse that has not finished. Use one of them at a
 * time.
 * @{
 */
/** @cond INTERNAL_HIDDEN */
#define PWM_FX3_FLAG_PULSE_NOW_POS 8
#define PWM_FX3_FLAG_PULSE_POS     9
/** @endcond */

/**
 * @brief The pulse is at the start of the period, so it starts at once
 * (the PULSENOW mode). The rest of the period is not waited for.
 */
#define PWM_FX3_FLAG_PULSE_NOW (1U << PWM_FX3_FLAG_PULSE_NOW_POS)

/**
 * @brief The pulse is at the end of the period, so it starts
 * @p period_cycles - @p pulse_cycles (at least 1) from now (the PULSE mode).
 */
#define PWM_FX3_FLAG_PULSE (1U << PWM_FX3_FLAG_PULSE_POS)
/** @} */

/**
 * @}
 */

#endif /* ZEPHYR_INCLUDE_DRIVERS_PWM_PWM_INFINEON_FX3_H_ */
