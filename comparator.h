#ifndef INC_COMPARATOR_H_
#define INC_COMPARATOR_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"      /* brings in stm32l4xx_hal.h (COMP, DAC, TIM types) */
#include <stdint.h>
#include <stddef.h>

/* ---------------- Settings may need to change ---------------- */

/* 1 = use DAC1 as the 1.65 V reference (DAC1 enabled in CubeMX)
 * 0 = no DAC (DAC1 disabled in CubeMX, Input[-] = external pin or VREFINT) */
#define COMP_USE_DAC         0

/* Window length in seconds. MUST match TIM7 in CubeMX:
 * T = (Prescaler + 1) * (Period + 1) / 80 MHz = 8000 * 10000 / 80e6 = 1 s */
#define COMP_WINDOW_S        1.0f

/* DAC value for the comparator reference (threshold).
 * Voltage = value / 4095 * 3.3 V, so 2048 is about 1.65 V. */
#define COMP_DAC_REF_VALUE   2048U

/* Radar transmit frequency (HB100 = 10.525 GHz) */
#define COMP_RADAR_F0_HZ     10.525e9f

/* Speed of light in m/s */
#define COMP_LIGHT_SPEED     3.0e8f

/* ---------------- Public functions ---------------- */

/* Store the CubeMX handles. Call once, after the MX_..._Init() calls.
 *   COMP_USE_DAC 1 : Comparator_Init(&hcomp1, &hdac1, &htim7);
 *   COMP_USE_DAC 0 : Comparator_Init(&hcomp1, &htim7);                 */
#if COMP_USE_DAC
void Comparator_Init(COMP_HandleTypeDef *hcomp,
                     DAC_HandleTypeDef  *hdac,
                     TIM_HandleTypeDef  *htim);
#else
void Comparator_Init(COMP_HandleTypeDef *hcomp,
                     TIM_HandleTypeDef  *htim);
#endif

/* Start (DAC reference ->) comparator -> 1 s timer. Returns HAL_OK if all started. */
HAL_StatusTypeDef Comparator_Start(void);

/* Stop the timer and the comparator. */
void Comparator_Stop(void);

/* Returns 1 once after each finished 1 s window, otherwise 0. */
uint8_t Comparator_NewDataReady(void);

/* Rising edges counted in the last finished window. */
uint32_t Comparator_GetCount(void);

/* Results of the last finished window. */
float Comparator_GetFrequencyHz(void);
float Comparator_GetSpeedMS(void);
float Comparator_GetSpeedKMH(void);

/* ---------------- Call these from the HAL callbacks in main.c ---------------- */

/* Call from HAL_COMP_TriggerCallback() */
void Comparator_OnEdge(COMP_HandleTypeDef *hcomp);

/* Call from HAL_TIM_PeriodElapsedCallback() */
void Comparator_OnTimerTick(TIM_HandleTypeDef *htim);

#ifdef __cplusplus
}
#endif

#endif /* INC_COMPARATOR_H_ */
