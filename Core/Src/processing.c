#include <math.h>
#include "processing.h"
#include "arm_math.h"            /* ARM CMSIS-DSP library */

#define HALF_N   (PROC_N / 2U)
#define PI_F     3.14159265358979f

/* ------------------------- private variables ---------------------------- */
static float s_win[PROC_N];      /* Hann window, computed once               */
static float s_mag[HALF_N];      /* magnitude of each frequency bin          */
static uint8_t s_use_window = 1; /* 1 = apply Hann window                    */

static arm_rfft_fast_instance_f32 s_fft;   /* FFT "handle" (settings+tables) */
static float32_t s_in[PROC_N];             /* FFT input (gets overwritten!)  */
static float32_t s_out[PROC_N];            /* FFT output, packed re/im pairs */

/* ------------------------------ public API ------------------------------- */

void Processing_Init(void)
{
    /* Hann window: 0 at both ends, 1 in the middle (smooth "hill") */
    for (uint32_t i = 0; i < PROC_N; i++)
    {
        s_win[i] = 0.5f * (1.0f - cosf(2.0f * PI_F * (float)i / (float)(PROC_N - 1)));
    }

    arm_rfft_fast_init_f32(&s_fft, PROC_N);          /* prepare N-point FFT */
}

void Processing_SetWindow(uint8_t on)
{
    s_use_window = on ? 1U : 0U;
}

const float *Processing_GetSpectrum(void)
{
    return s_mag;
}

void Processing_Run(const uint16_t *raw, ProcResult *out)
{
    /* ---- 1. average of the batch = the DC offset (about 2048 = 1.65 V) ---- */
    float sum = 0.0f;
    for (uint32_t i = 0; i < PROC_N; i++) { sum += (float)raw[i]; }
    float mean = sum / (float)PROC_N;

    /* ---- 2. remove offset, apply window, 3. FFT, magnitude ---- */
    for (uint32_t i = 0; i < PROC_N; i++)
    {
        float x = (float)raw[i] - mean;
        s_in[i] = s_use_window ? x * s_win[i] : x;
    }
    arm_rfft_fast_f32(&s_fft, s_in, s_out, 0);        /* 0 = forward FFT       */
    arm_cmplx_mag_f32(s_out, s_mag, HALF_N);          /* sqrt(re^2 + im^2)     */
    s_mag[0] = 0.0f;   /* bin 0 holds DC (+ packed Nyquist value): ignore it   */

    /* ---- 4. strongest bin inside the search band ---- */
    const float bin_hz = (float)PROC_FS_HZ / (float)PROC_N;       /* 3.906 Hz */
    uint32_t k_min = (uint32_t)(PROC_F_MIN_HZ / bin_hz);
    uint32_t k_max = (uint32_t)(PROC_F_MAX_HZ / bin_hz);
    if (k_min < 1U)          { k_min = 1U; }
    if (k_max > HALF_N - 2U) { k_max = HALF_N - 2U; }

    uint32_t k = k_min;
    float peak = s_mag[k_min];
    for (uint32_t i = k_min + 1U; i <= k_max; i++)
    {
        if (s_mag[i] > peak) { peak = s_mag[i]; k = i; }
    }

    /* Peak size in ADC codes: a sine of amplitude A gives a peak of about
       A x N / 4 with the Hann window, A x N / 2 without.                   */
    float amplitude = peak * (s_use_window ? 4.0f : 2.0f) / (float)PROC_N;

    out->peak_bin  = k;
    out->amplitude = amplitude;

    if (amplitude < PROC_MIN_AMPL)                  /* nothing moving */
    {
        out->freq_hz  = 0.0f;
        out->speed_ms = 0.0f;
        out->valid    = 0U;
        return;
    }

    /* ---- 4a. edge check: the peak must be a real top, not the slope of a
               signal just outside the band (e.g. 180 Hz leaking into bin 47) ---- */
    if (s_mag[k - 1U] > peak || s_mag[k + 1U] > peak)
    {
        out->freq_hz  = 0.0f;
        out->speed_ms = 0.0f;
        out->valid    = 0U;
        return;
    }

    /* ---- 4b. harmonic check: is this peak only the 2nd or 3rd harmonic of a
               stronger signal BELOW the band (e.g. 171 Hz shows up at 342 Hz)? ---- */
    for (uint32_t h = 2U; h <= 3U; h++)
    {
        uint32_t kf = (k + h / 2U) / h;                /* bin nearest to f / h   */
        float sub = s_mag[kf];
        if (s_mag[kf - 1U] > sub) { sub = s_mag[kf - 1U]; }
        if (s_mag[kf + 1U] > sub) { sub = s_mag[kf + 1U]; }
        if (sub > 0.5f * peak)                         /* strong fundamental     */
        {
            out->freq_hz  = 0.0f;
            out->speed_ms = 0.0f;
            out->valid    = 0U;
            return;
        }
    }

    /* ---- 5. parabolic interpolation: true peak between bins ---- */
    float a = s_mag[k - 1U], b = s_mag[k], c = s_mag[k + 1U];
    float denom = a - 2.0f * b + c;
    float delta = (fabsf(denom) > 1e-12f) ? 0.5f * (a - c) / denom : 0.0f;
    if (delta >  0.5f) { delta =  0.5f; }
    if (delta < -0.5f) { delta = -0.5f; }

    out->freq_hz  = ((float)k + delta) * bin_hz;                      /* Hz  */

    /* final check: the refined frequency must be inside the band */
    if (out->freq_hz < PROC_F_MIN_HZ || out->freq_hz > PROC_F_MAX_HZ)
    {
        out->freq_hz  = 0.0f;
        out->speed_ms = 0.0f;
        out->valid    = 0U;
        return;
    }

    /* ---- 6. Doppler: v = c x f / (2 x f_t) ---- */
    out->speed_ms = out->freq_hz * PROC_C_LIGHT / (2.0f * PROC_F_TX_HZ);  /* m/s */
    out->valid    = 1U;
}
