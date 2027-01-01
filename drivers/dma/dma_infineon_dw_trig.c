/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Apart from the driver, because the vendor's headers define the register names
 * it defines for itself
 */

#include <errno.h>

#include <cy_trigmux.h>

#include "dma_infineon_dw_trig.h"

int ifx_dw_dma_mux_trigger(uint32_t line)
{
	return (Cy_TrigMux_SwTrigger(line, CY_TRIGGER_TWO_CYCLES) == CY_TRIGMUX_SUCCESS) ? 0 : -EIO;
}
