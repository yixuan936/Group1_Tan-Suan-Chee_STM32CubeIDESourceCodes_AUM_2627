#include "comparator.h"

/* Handles stored by Comparator_Init() */
static COMP_HandleTypeDef *s_hcomp = NULL;
#if COMP_USE_DAC
static DAC_HandleTypeDef  *s_hdac  = NULL;
#endif
static TIM_HandleTypeDef  *s_htim  = NULL;

/* Shared with interrupts, so they are volatile */
static volatile uint32_t s_edgeCount = 0;   /* edges in the current window    */
static volatile uint32_t s_lastCount = 0;   /* edges in the last full window  */
static volatile uint8_t  s_newData   = 0;   /* 1 when a window just finished  */

#if COMP_USE_DAC
void Comparator_Init(COMP_HandleTypeDef *hcomp,
                     DAC_HandleTypeDef  *hdac,
                     TIM_HandleTypeDef  *htim)
{
    s_hdac  = hdac;
#else
void Comparator_Init(COMP_HandleTypeDef *hcomp,
                     TIM_HandleTypeDef  *htim)
{
#endif
    s_hcomp = hcomp;
    s_htim  = htim;

    s_edgeCount = 0;
    s_lastCount = 0;
    s_newData   = 0;
}

HAL_StatusTypeDef Comparator_Start(void)
{
    if (s_hcomp == NULL || s_htim == NULL) {
        return HAL_ERROR;
    }

#if COMP_USE_DAC
    /* 1. Reference voltage first (set the value, then switch the DAC on) */
    if (s_hdac == NULL) {
        return HAL_ERROR;
    }
    if (HAL_DAC_SetValue(s_hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R,
                         COMP_DAC_REF_VALUE) != HAL_OK) {
        return HAL_ERROR;
    }
    if (HAL_DAC_Start(s_hdac, DAC_CHANNEL_1) != HAL_OK) {
        return HAL_ERROR;
    }
#endif

    /* 2. Comparator (also enables its rising-edge interrupt) */
    if (HAL_COMP_Start(s_hcomp) != HAL_OK) {
        return HAL_ERROR;
    }

    /* 3. 1 s window timer last, so the first window starts clean */
    s_edgeCount = 0;
    __HAL_TIM_CLEAR_FLAG(s_htim, TIM_FLAG_UPDATE);   /* avoid an instant first tick */
    if (HAL_TIM_Base_Start_IT(s_htim) != HAL_OK) {
        return HAL_ERROR;
    }

    return HAL_OK;
}

void Comparator_Stop(void)
{
    if (s_htim  != NULL) HAL_TIM_Base_Stop_IT(s_htim);
    if (s_hcomp != NULL) HAL_COMP_Stop(s_hcomp);
}

uint8_t Comparator_NewDataReady(void)
{
    if (s_newData) {
        s_newData = 0;
        return 1;
    }
    return 0;
}

uint32_t Comparator_GetCount(void)
{
    return s_lastCount;
}

float Comparator_GetFrequencyHz(void)
{
    return (float)s_lastCount / COMP_WINDOW_S;
}

float Comparator_GetSpeedMS(void)
{
    /* v = f_d * c / (2 * f0)  ->  about f * 0.01425 */
    return Comparator_GetFrequencyHz() * COMP_LIGHT_SPEED
           / (2.0f * COMP_RADAR_F0_HZ);
}

float Comparator_GetSpeedKMH(void)
{
    return Comparator_GetSpeedMS() * 3.6f;
}

/* Runs inside the COMP1 interrupt: one rising edge = one count */
void Comparator_OnEdge(COMP_HandleTypeDef *hcomp)
{
    if (hcomp == s_hcomp) {
        s_edgeCount++;
    }
}

/* Runs inside the TIM7 interrupt every 1 s: save the count and restart */
void Comparator_OnTimerTick(TIM_HandleTypeDef *htim)
{
    if (htim == s_htim) {
        s_lastCount = s_edgeCount;
        s_edgeCount = 0;
        s_newData   = 1;
    }
}
