#ifndef PROCESSING_H
#define PROCESSING_H

#include "main.h"
#include "adc.h"                 /* ADC_N and ADC_FS_HZ */

/* ------------------------------ settings -------------------------------- */
#define PROC_N           ADC_N          /* FFT size (must be a power of 2)   */
#define PROC_FS_HZ        ADC_FS_HZ      /* sampling rate                     */

#define PROC_F_MIN_HZ     185.0f        /* peak search band = filter passband */
#define PROC_F_MAX_HZ     600.0f        /* (lower / upper cut-off, Hz)        */

#define PROC_MIN_AMPL     30.0f          /* peak smaller than this (in ADC
                                            codes, ~24 mV) = "no signal".
                                            Tune it by testing.              */

#define PROC_C_LIGHT      3.0e8f         /* speed of light, m/s               */
#define PROC_F_TX_HZ      10.525e9f      /* HB100 transmit frequency, Hz      */

/* ------------------------------ result ---------------------------------- */
typedef struct
{
    float    freq_hz;     /* detected Doppler frequency (Hz)                  */
    float    speed_ms;    /* speed in m/s                                     */
    float    amplitude;   /* size of the peak, in ADC codes (approx.)         */
    uint32_t peak_bin;    /* FFT bin number of the peak                       */
    uint8_t  valid;       /* 1 = real signal found, 0 = no signal             */
} ProcResult;

/* ------------------------------ functions ------------------------------- */
void Processing_Init(void);                               /* once, USER CODE 2 */
void Processing_Run(const uint16_t *raw, ProcResult *out); /* one batch        */
void Processing_SetWindow(uint8_t on);                    /* 1 = Hann, 0 = none */
const float *Processing_GetSpectrum(void);                /* PROC_N/2 magnitudes */

#endif /* PROCESSING_H */
