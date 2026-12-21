#ifndef ADC_H            /* include guard: stops this file being included twice */
#define ADC_H

#include "main.h"        /* gives the HAL types (uint16_t, HAL_StatusTypeDef ...) */

/* ------------------------------ constants ------------------------------- */
#define ADC_N          1024U   /* samples per batch (buffer length)            */
#define ADC_FS_HZ      4000U   /* sampling rate in Hz - must match TIM6 setting */
#define ADC_VREF_MV    3300U   /* ADC reference voltage in millivolts           */
#define ADC_MAX_CODE   4095U   /* largest 12-bit ADC result                     */

/* Simple statistics of one batch (all values are raw ADC codes 0..4095) */
typedef struct
{
    uint16_t min;    /* smallest sample in the batch */
    uint16_t max;    /* largest sample in the batch  */
    uint16_t mean;   /* average of all samples (= the DC offset level) */
} ADC_Stats;

/* ------------------------------ functions ------------------------------- */

/* Calibrate ADC1 and start the first batch. Call ONCE in USER CODE 2.
   Returns HAL_OK if everything started correctly. */
HAL_StatusTypeDef ADC_Init(void);

/* Returns 1 when a full batch of ADC_N samples is waiting, otherwise 0. */
uint8_t ADC_IsReady(void);

/* Returns the address of the sample buffer (ADC_N values, raw codes).
   Only read it after ADC_IsReady() has returned 1. */
const uint16_t *ADC_GetBuffer(void);

/* Start collecting the next batch (call after finished using the data). */
HAL_StatusTypeDef ADC_Restart(void);

/* Convert one raw ADC code to millivolts (integer maths, no float needed). */
uint32_t ADC_CodeToMilliVolts(uint16_t code);

/* Convert one raw ADC code to volts (float). */
float ADC_CodeToVolts(uint16_t code);

/* Fill *stats with the min, max and mean of the current batch. */
void ADC_GetStats(ADC_Stats *stats);

/* Number of ADC/DMA errors seen so far (0 = good). */
uint32_t ADC_GetErrorCount(void);

#endif /* ADC_H */
