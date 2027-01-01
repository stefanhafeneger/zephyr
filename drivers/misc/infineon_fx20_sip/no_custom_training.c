/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Infineon's driver for the interface refers to its custom LVDS link training,
 * which needs Infineon's DMA manager and USB stack. It runs only once
 * Cy_LVDS_CustomTraining_Select() has been given such a manager, which there is
 * none of here, so these are never reached.
 */

#include <cy_lvds.h>

void Cy_LVDS_CustomTraining_Init(void)
{
}

cy_en_lvds_status_t Cy_LVDS_CustomTraining_Enable(LVDSSS_LVDS_Type *base,
						  cy_stc_lvds_context_t *pDrvCtxt, uint8_t portNo,
						  bool isWL, uint8_t nLanes,
						  uint8_t phyTrainingPattern,
						  cy_stc_hbdma_mgr_context_t *pDmaMgr)
{
	return CY_LVDS_CONFIG_ERROR;
}
