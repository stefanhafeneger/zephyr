/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_SOC_INFINEON_FX3_PINCTRL_SOC_H_
#define ZEPHYR_SOC_INFINEON_FX3_PINCTRL_SOC_H_

#include <zephyr/devicetree.h>
#include <zephyr/types.h>
#include <zephyr/dt-bindings/pinctrl/infineon-fx3-pinctrl.h>

/** One pin of a pinctrl state. */
typedef struct {
	uint16_t pinmux; /**< FX3_PINMUX(gpio, function) */
	uint8_t bias;    /**< 0 none, 1 pull-up, 2 pull-down (enum fx3_pad_bias) */
	uint8_t drive;   /**< 0 keep, else drive-strength enum index + 1 */
} pinctrl_soc_pin_t;

#define Z_PINCTRL_FX3_BIAS(node_id)                                                                \
	(DT_PROP(node_id, bias_pull_up) ? 1U : (DT_PROP(node_id, bias_pull_down) ? 2U : 0U))

#define Z_PINCTRL_FX3_DRIVE(node_id)                                                               \
	COND_CODE_1(DT_NODE_HAS_PROP(node_id, drive_strength),                                    \
		    (DT_ENUM_IDX(node_id, drive_strength) + 1U), (0U))

#define Z_PINCTRL_STATE_PIN_INIT(node_id, prop, idx)                                               \
	{.pinmux = DT_PROP_BY_IDX(node_id, prop, idx),                                             \
	 .bias = Z_PINCTRL_FX3_BIAS(node_id),                                                      \
	 .drive = Z_PINCTRL_FX3_DRIVE(node_id)},

#define Z_PINCTRL_STATE_PINS_INIT(node_id, prop)                                                   \
	{DT_FOREACH_CHILD_VARGS(DT_PHANDLE(node_id, prop), DT_FOREACH_PROP_ELEM, pinmux,           \
				Z_PINCTRL_STATE_PIN_INIT)}

#endif /* ZEPHYR_SOC_INFINEON_FX3_PINCTRL_SOC_H_ */
