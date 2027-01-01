/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The TCPWM function and macros in the PDL use a complex set of arrays and marcos to
 * reference a specific TCPWM instance.  With the information in the .dtsi file, we
 * have the absolute address for each TCPWM instance.  We will make use of that
 * when we provide the ADDRESS to the macros below.  This means that the cntNum parameter
 * is always 0.
 */

#if !defined(ZEPHYR_INCLUDE_DRIVERS_TIMER_IFX_TCPWM_TIMER_H)
#define ZEPHYR_INCLUDE_DRIVERS_TIMER_IFX_TCPWM_TIMER_H

#include <stdint.h>
#include "cy_tcpwm.h"

/* The macros below take the address of a counter's registers */
#if (CY_IP_MXTCPWM_VERSION == 1U)
/* Version 1 of the library wants the block and the counter's number in it */
#define IFX_TCPWM_BLOCK(ADDRESS) ((TCPWM_Type *)((uint32_t)(ADDRESS) & ~0xffffU))
#define IFX_TCPWM_CNT(ADDRESS)   ((((uint32_t)(ADDRESS) & 0xffffU) - 0x100U) / 0x40U)
#else
#define IFX_TCPWM_BLOCK(ADDRESS) ((TCPWM_Type *)(ADDRESS))
#define IFX_TCPWM_CNT(ADDRESS)   0
#endif

/** @cond INTERNAL_HIDDEN */
#define IFX_TCPWM_Block_EnableCompare0Swap(ADDRESS, ENABLE)                                        \
	Cy_TCPWM_Block_EnableCompare0Swap(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), ENABLE)
#define IFX_TCPWM_Block_EnableCompare1Swap(ADDRESS, ENABLE)                                        \
	Cy_TCPWM_Block_EnableCompare1Swap(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), ENABLE)
#define IFX_TCPWM_Block_GetCC0BufVal(ADDRESS)                                                      \
	Cy_TCPWM_Block_GetCC0BufVal(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Block_GetCC0Val(ADDRESS)                                                         \
	Cy_TCPWM_Block_GetCC0Val(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Block_GetCC1BufVal(ADDRESS)                                                      \
	Cy_TCPWM_Block_GetCC1BufVal(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Block_GetCC1Val(ADDRESS)                                                         \
	Cy_TCPWM_Block_GetCC1Val(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Block_GetCounter(ADDRESS)                                                        \
	Cy_TCPWM_Block_GetCounter(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Block_GetPeriod(ADDRESS)                                                         \
	Cy_TCPWM_Block_GetPeriod(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Block_SetCC0BufVal(ADDRESS, COMPARE1)                                            \
	Cy_TCPWM_Block_SetCC0BufVal(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), COMPARE1)
#define IFX_TCPWM_Block_SetCC0Val(ADDRESS, COMPARE0)                                               \
	Cy_TCPWM_Block_SetCC0Val(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), COMPARE0)
#define IFX_TCPWM_Block_SetCC1BufVal(ADDRESS, COMPAREBUF1)                                         \
	Cy_TCPWM_Block_SetCC1BufVal(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), COMPAREBUF1)
#define IFX_TCPWM_Block_SetCC1Val(ADDRESS, COMPARE1)                                               \
	Cy_TCPWM_Block_SetCC1Val(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), COMPARE1)
#define IFX_TCPWM_Block_SetCounter(ADDRESS, COUNT)                                                 \
	Cy_TCPWM_Block_SetCounter(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), COUNT)
#define IFX_TCPWM_Block_SetPeriod(ADDRESS, PERIOD)                                                 \
	Cy_TCPWM_Block_SetPeriod(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), PERIOD)
#define IFX_TCPWM_ClearInterrupt(ADDRESS, SOURCE)                                                  \
	Cy_TCPWM_ClearInterrupt(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), SOURCE)
#define IFX_TCPWM_Disable_Single(ADDRESS)                                                          \
	Cy_TCPWM_Disable_Single(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Enable_Single(ADDRESS)                                                           \
	Cy_TCPWM_Enable_Single(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_GetInterruptMask(ADDRESS)                                                        \
	Cy_TCPWM_GetInterruptMask(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_GetInterruptStatus(ADDRESS)                                                      \
	Cy_TCPWM_GetInterruptStatus(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_GetInterruptStatusMasked(ADDRESS)                                                \
	Cy_TCPWM_GetInterruptStatusMasked(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_GetTrigPinLevel(ADDRESS, TRIGGERSELECT)                                          \
	Cy_TCPWM_GetTrigPinLevel(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), TRIGGERSELECT)
#define IFX_TCPWM_SetDebugFreeze(ADDRESS, ENABLE)                                                  \
	Cy_TCPWM_SetDebugFreeze(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), ENABLE)
#define IFX_TCPWM_SetInterrupt(ADDRESS, SOURCE)                                                    \
	Cy_TCPWM_SetInterrupt(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), SOURCE)
#define IFX_TCPWM_SetInterruptMask(ADDRESS, MASK)                                                  \
	Cy_TCPWM_SetInterruptMask(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), MASK)
#define IFX_TCPWM_TriggerCapture0(ADDRESS)                                                         \
	Cy_TCPWM_TriggerCapture0(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_TriggerCapture1(ADDRESS)                                                         \
	Cy_TCPWM_TriggerCapture1(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_TriggerStart_Single(ADDRESS)                                                     \
	Cy_TCPWM_TriggerStart_Single(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_TriggerStopOrKill_Single(ADDRESS)                                                \
	Cy_TCPWM_TriggerStopOrKill_Single(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))

#define IFX_TCPWM_Counter_DeInit(ADDRESS, CONFIG)                                                  \
	Cy_TCPWM_Counter_DeInit(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), CONFIG)
#define IFX_TCPWM_Counter_Disable(ADDRESS)                                                         \
	Cy_TCPWM_Counter_Disable(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Counter_Enable(ADDRESS)                                                          \
	Cy_TCPWM_Counter_Enable(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Counter_EnableCompare0Swap(ADDRESS, ENABLE)                                      \
	Cy_TCPWM_Counter_EnableCompare0Swap(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS),      \
					    ENABLE)
#define IFX_TCPWM_Counter_EnableCompare1Swap(ADDRESS, ENABLE)                                      \
	Cy_TCPWM_Counter_EnableCompare1Swap(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS),      \
					    ENABLE)
#define IFX_TCPWM_Counter_EnableSwap(ADDRESS, ENABLE)                                              \
	Cy_TCPWM_Counter_EnableSwap(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), ENABLE)
#define IFX_TCPWM_Counter_GetCapture0BufVal(ADDRESS)                                               \
	Cy_TCPWM_Counter_GetCapture0BufVal(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Counter_GetCapture0Val(ADDRESS)                                                  \
	Cy_TCPWM_Counter_GetCapture0Val(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Counter_GetCapture1BufVal(ADDRESS)                                               \
	Cy_TCPWM_Counter_GetCapture1BufVal(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Counter_GetCapture1Val(ADDRESS)                                                  \
	Cy_TCPWM_Counter_GetCapture1Val(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Counter_GetCompare0BufVal(ADDRESS)                                               \
	Cy_TCPWM_Counter_GetCompare0BufVal(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Counter_GetCompare0Val(ADDRESS)                                                  \
	Cy_TCPWM_Counter_GetCompare0Val(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Counter_GetCompare1BufVal(ADDRESS)                                               \
	Cy_TCPWM_Counter_GetCompare1BufVal(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Counter_GetCompare1Val(ADDRESS)                                                  \
	Cy_TCPWM_Counter_GetCompare1Val(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Counter_GetCounter(ADDRESS)                                                      \
	Cy_TCPWM_Counter_GetCounter(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Counter_GetPeriod(ADDRESS)                                                       \
	Cy_TCPWM_Counter_GetPeriod(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Counter_GetStatus(ADDRESS)                                                       \
	Cy_TCPWM_Counter_GetStatus(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_Counter_Init(ADDRESS, CONFIG)                                                    \
	Cy_TCPWM_Counter_Init(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), CONFIG)
#define IFX_TCPWM_Counter_SetCompare0BufVal(ADDRESS, COMPARE1)                                     \
	Cy_TCPWM_Counter_SetCompare0BufVal(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS),       \
					   COMPARE1)
#define IFX_TCPWM_Counter_SetCompare0Val(ADDRESS, COMPARE0)                                        \
	Cy_TCPWM_Counter_SetCompare0Val(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), COMPARE0)
#define IFX_TCPWM_Counter_SetCompare1BufVal(ADDRESS, COMPAREBUF1)                                  \
	Cy_TCPWM_Counter_SetCompare1BufVal(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS),       \
					   COMPAREBUF1)
#define IFX_TCPWM_Counter_SetCompare1Val(ADDRESS, COMPARE1)                                        \
	Cy_TCPWM_Counter_SetCompare1Val(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), COMPARE1)
#define IFX_TCPWM_Counter_SetCounter(ADDRESS, COUNT)                                               \
	Cy_TCPWM_Counter_SetCounter(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), COUNT)
#define IFX_TCPWM_Counter_SetDirection_Change_Mode(ADDRESS, DIRECTION_MODE)                        \
	Cy_TCPWM_Counter_SetDirection_Change_Mode(IFX_TCPWM_BLOCK(ADDRESS),                        \
						  IFX_TCPWM_CNT(ADDRESS), DIRECTION_MODE)
#define IFX_TCPWM_Counter_SetPeriod(ADDRESS, PERIOD)                                               \
	Cy_TCPWM_Counter_SetPeriod(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), PERIOD)

#define IFX_TCPWM_PWM_Disable(ADDRESS)                                                             \
	Cy_TCPWM_PWM_Disable(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_PWM_Enable(ADDRESS)                                                              \
	Cy_TCPWM_PWM_Enable(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_PWM_EnableCompare0Swap(ADDRESS, ENABLE)                                          \
	Cy_TCPWM_PWM_EnableCompare0Swap(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), ENABLE)
#define IFX_TCPWM_PWM_EnableLineSelectSwap(ADDRESS, ENABLE)                                        \
	Cy_TCPWM_PWM_EnableLineSelectSwap(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), ENABLE)
#define IFX_TCPWM_PWM_EnablePeriodSwap(ADDRESS, ENABLE)                                            \
	Cy_TCPWM_PWM_EnablePeriodSwap(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), ENABLE)
#define IFX_TCPWM_PWM_EnableSwap(ADDRESS, ENABLE)                                                  \
	Cy_TCPWM_PWM_EnableSwap(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), ENABLE)
#define IFX_TCPWM_PWM_GetCompare0BufVal(ADDRESS)                                                   \
	Cy_TCPWM_PWM_GetCompare0BufVal(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_PWM_GetCompare0Val(ADDRESS)                                                      \
	Cy_TCPWM_PWM_GetCompare0Val(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_PWM_GetCounter(ADDRESS)                                                          \
	Cy_TCPWM_PWM_GetCounter(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_PWM_GetDtCounter(ADDRESS)                                                        \
	Cy_TCPWM_PWM_GetDtCounter(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_PWM_GetPeriod0(ADDRESS)                                                          \
	Cy_TCPWM_PWM_GetPeriod0(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_PWM_GetPeriod1(ADDRESS)                                                          \
	Cy_TCPWM_PWM_GetPeriod1(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_PWM_GetStatus(ADDRESS)                                                           \
	Cy_TCPWM_PWM_GetStatus(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_TCPWM_PWM_Init(ADDRESS, CONFIG)                                                        \
	Cy_TCPWM_PWM_Init(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), CONFIG)
#define IFX_TCPWM_PWM_PWMDeadTime(ADDRESS, DEADTIME)                                               \
	Cy_TCPWM_PWM_PWMDeadTime(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), DEADTIME)
#define IFX_TCPWM_PWM_PWMDeadTimeBuff(ADDRESS, DEADTIME)                                           \
	Cy_TCPWM_PWM_PWMDeadTimeBuff(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), DEADTIME)
#define IFX_TCPWM_PWM_PWMDeadTimeBuffN(ADDRESS, DEADTIME)                                          \
	Cy_TCPWM_PWM_PWMDeadTimeBuffN(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), DEADTIME)
#define IFX_TCPWM_PWM_PWMDeadTimeN(ADDRESS, DEADTIME)                                              \
	Cy_TCPWM_PWM_PWMDeadTimeN(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), DEADTIME)
#define IFX_TCPWM_PWM_SetCompare0BufVal(ADDRESS, COMPAREBUF0)                                      \
	Cy_TCPWM_PWM_SetCompare0BufVal(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS),           \
				       COMPAREBUF0)
#define IFX_TCPWM_PWM_SetCompare0Val(ADDRESS, COMPARE0)                                            \
	Cy_TCPWM_PWM_SetCompare0Val(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), COMPARE0)
#define IFX_TCPWM_PWM_SetCounter(ADDRESS, COUNT)                                                   \
	Cy_TCPWM_PWM_SetCounter(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), COUNT)
#define IFX_TCPWM_PWM_SetDT(ADDRESS, DEADTIME)                                                     \
	Cy_TCPWM_PWM_SetDT(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), DEADTIME)
#define IFX_TCPWM_PWM_SetDTBuff(ADDRESS, DEADTIME)                                                 \
	Cy_TCPWM_PWM_SetDTBuff(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), DEADTIME)
#define IFX_TCPWM_PWM_SetPeriod0(ADDRESS, PERIOD0)                                                 \
	Cy_TCPWM_PWM_SetPeriod0(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), PERIOD0)
#define IFX_TCPWM_PWM_SetPeriod1(ADDRESS, PERIOD1)                                                 \
	Cy_TCPWM_PWM_SetPeriod1(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), PERIOD1)
#define IFX_TCPWM_TriggerCaptureOrSwap_Single(ADDRESS)                                             \
	Cy_TCPWM_TriggerCaptureOrSwap_Single(IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS))
#define IFX_en_tcpwm_status_t(ADDRESS, MODE, PERIOD, DUTY, LIMITER)                                \
	cy_en_tcpwm_status_t Cy_TCPWM_PWM_Configure_Dithering(                                     \
		IFX_TCPWM_BLOCK(ADDRESS), IFX_TCPWM_CNT(ADDRESS), MODE, PERIOD, DUTY, LIMITER)
/** @endcond */
#endif /* ZEPHYR_INCLUDE_DRIVERS_TIMER_IFX_TCPWM_TIMER_H */
