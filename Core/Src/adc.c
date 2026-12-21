#include "adc.h"

/* The handles below are created by CubeMX in main.c.
   "extern" means: they exist in another file, let this file use them. */
extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim6;

/* ------------------------- private variables ---------------------------- */
/* "static" = private to this file; other files use the functions instead.   */

static uint16_t s_buf[ADC_N];            /* the sample buffer (filled by DMA)  */
static volatile uint8_t  s_ready  = 0;   /* 1 = batch complete (set in callback)*/
static volatile uint32_t s_errors = 0;   /* counts ADC/DMA errors               */
/* volatile: these change inside interrupts, so the compiler must always
   re-read them from memory instead of keeping an old copy.                  */

/* ------------------------- public functions ----------------------------- */

HAL_StatusTypeDef ADC_Init(void)
{
    /* 1. Calibrate: the ADC measures its own small internal error and
          corrects it. Must be done while the ADC is not running.          */
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
    {
        return HAL_ERROR;
    }

    s_ready = 0;

    /* 2. Arm the ADC + DMA: "on every trigger, convert PA1 and let DMA
          store the result in s_buf, until ADC_N results are stored".
          (Nothing is measured yet - the ADC waits for TIM6.)               */
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_buf, ADC_N) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* 3. Start TIM6. From now on a sample is taken every 250 us.           */
    return HAL_TIM_Base_Start(&htim6);
}

uint8_t ADC_IsReady(void)
{
    return s_ready;
}

const uint16_t *ADC_GetBuffer(void)
{
    return s_buf;        /* the name of an array = the address of its first slot */
}

HAL_StatusTypeDef ADC_Restart(void)
{
    /* Stop the ADC/DMA cleanly (resets the HAL state so it can start again) */
    HAL_ADC_Stop_DMA(&hadc1);

    s_ready = 0;

    /* Make the next batch start from a fresh timer period */
    __HAL_TIM_SET_COUNTER(&htim6, 0);

    /* Arm ADC + DMA for the next ADC_N samples */
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_buf, ADC_N) != HAL_OK)
    {
        s_errors++;
        return HAL_ERROR;
    }

    /* Restart the 4 kHz trigger */
    return HAL_TIM_Base_Start(&htim6);
}

uint32_t ADC_CodeToMilliVolts(uint16_t code)
{
    /* mV = code x 3300 / 4095. Multiply first, then divide, so the integer
       division does not throw the answer away (2048*3300/4095 = 1650 mV).   */
    return ((uint32_t)code * ADC_VREF_MV) / ADC_MAX_CODE;
}

float ADC_CodeToVolts(uint16_t code)
{
    /* The "f" keeps the maths in fast single-precision float */
    return (float)code * 3.3f / 4095.0f;
}

void ADC_GetStats(ADC_Stats *stats)
{
    uint32_t sum = 0;          /* 1024 x 4095 = 4.2 million fits in 32 bits */
    uint16_t mn  = 0xFFFF;     /* start "too big" so the first sample replaces it */
    uint16_t mx  = 0;          /* start "too small" */

    for (uint32_t i = 0; i < ADC_N; i++)
    {
        uint16_t v = s_buf[i];
        sum += v;
        if (v < mn) { mn = v; }
        if (v > mx) { mx = v; }
    }

    stats->min  = mn;                       /* "->" = member through a pointer */
    stats->max  = mx;
    stats->mean = (uint16_t)(sum / ADC_N);
}

uint32_t ADC_GetErrorCount(void)
{
    return s_errors;
}


/* Called when DMA has filled the whole buffer (ADC_N samples). */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)          /* make sure it is our ADC */
    {
        HAL_TIM_Base_Stop(&htim6);       /* no more triggers -> no overrun */
        s_ready = 1;                     /* tell main() the data is ready  */
    }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        s_errors++;
    }
}
