/* ========================================
 *
 * Copyright YOUR COMPANY, THE YEAR
 * All Rights Reserved
 * UNPUBLISHED, LICENSED SOFTWARE.
 *
 * CONFIDENTIAL AND PROPRIETARY INFORMATION
 * WHICH IS THE PROPERTY OF your company.
 *
 * ========================================
*/


#ifndef DSP_ENGINE_H
#define DSP_ENGINE_H

#include <stdint.h>

#include "app_config.h"

/* =========================================================
 * Fixed-point filter configuration
 * ========================================================= */

/*
 * Coefficients use signed Q2.30 format.
 *
 * Denominator convention:
 *
 * H(z) = (b0 + b1*z^-1 + b2*z^-2)
 *        --------------------------------
 *        (1 + a1*z^-1 + a2*z^-2)
 *
 * All five coefficients are stored as signed int32_t.
 */

typedef struct
{
    int32_t b0;
    int32_t b1;
    int32_t b2;

    int32_t a1;
    int32_t a2;

} DSP_BiquadQ30_t;


/* =========================================================
 * DSP configuration
 * ========================================================= */

typedef struct
{
    uint8_t lpfEnabled;

    DSP_BiquadQ30_t lpfCoefficients;

    /*
     * Calibrated voltage corresponding to
     * a Q15 input amplitude of 32768.
     */
    uint32_t fullScalePeak_mV;

} DSP_Config_t;


/* =========================================================
 * DSP output
 * ========================================================= */

typedef struct
{
    /* DC through Nyquist */
    uint16_t bins_mV_q4[APP_SPECTRUM_BINS];

} DSP_Spectrum_t;


/* =========================================================
 * DSP diagnostics
 * ========================================================= */

typedef struct
{
    uint32_t inputClippingCount;

    uint32_t filterSaturationCount;

    uint32_t fftSaturationCount;

    uint32_t invalidFrameCount;

} DSP_Diagnostics_t;


/* =========================================================
 * DSP status
 * ========================================================= */

typedef enum
{
    DSP_STATUS_OK = 0,

    DSP_STATUS_INVALID_ARGUMENT,

    DSP_STATUS_INVALID_CONFIGURATION,

    DSP_STATUS_INVALID_FILTER,

    DSP_STATUS_PROCESSING_ERROR

} DSP_Status_t;


/* =========================================================
 * Public API
 * ========================================================= */

/* Initialize DSP state and default configuration */
DSP_Status_t DSP_Init(void);

/* Update LPF configuration */
DSP_Status_t DSP_SetLPFConfig(
    const DSP_BiquadQ30_t *coefficients,
    uint8_t enable
);

/* Update calibrated full-scale peak voltage */
DSP_Status_t DSP_SetCalibration(
    uint32_t fullScalePeak_mV
);

/* Reset persistent biquad filter states */
void DSP_ResetFilterState(void);
void DSP_ResetBiquadState(void);
/* Stage timings (elapsed CPU cycles including interrupt/preemption time). */
extern volatile uint32_t dspLpfCycles, dspDcCycles, dspWindowCycles;
extern volatile uint32_t dspFftCycles, dspMagnitudeCycles;

/*
 * Process one complete 128-sample frame.
 *
 * Input:
 *     Signed Q15 samples.
 *
 * Output:
 *     65 calibrated spectral magnitudes in mV.
 */
DSP_Status_t DSP_ProcessFrame(
    const int16_t input_q15[APP_FFT_SIZE],
    DSP_Spectrum_t *spectrum
);

/* Retrieve cumulative DSP diagnostic counters */
void DSP_GetDiagnostics(
    DSP_Diagnostics_t *diagnostics
);

/* Clear diagnostic counters */
void DSP_ClearDiagnostics(void);

#endif /* DSP_ENGINE_H */



/* [] END OF FILE */
