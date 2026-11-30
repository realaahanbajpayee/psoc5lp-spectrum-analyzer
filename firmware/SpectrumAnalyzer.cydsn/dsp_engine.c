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


#include "dsp_engine.h"
#include "perf_monitor.h"

#include <stddef.h>
#include <stdint.h>
#include <limits.h>

/* ============================================================
 * DSP ENGINE CONSTANTS
 * ============================================================ */

#define DSP_Q15_SHIFT                  15u
#define DSP_Q30_SHIFT                  30u

#define DSP_FFT_SIZE                   128u
#define DSP_FFT_HALF                   64u

#define DSP_DC_ESTIMATOR_SHIFT         14u

#define DSP_HANN_SUM_Q15               2097088ULL

#define DSP_INTERIOR_BIN_SCALE        (2ULL * DSP_FFT_SIZE)
#define DSP_ENDPOINT_BIN_SCALE        DSP_FFT_SIZE


/* ============================================================
 * PRECOMPUTED PERIODIC HANN WINDOW — Q15
 * ============================================================ */

static const int16_t hannWindowQ15[DSP_FFT_SIZE] =
{
    0, 20, 79, 177, 315, 491, 705, 958,
    1247, 1573, 1935, 2331, 2761, 3224, 3719, 4244,
    4799, 5381, 5990, 6624, 7281, 7961, 8660, 9379,
    10114, 10864, 11628, 12403, 13187, 13980, 14778, 15580,
    16383, 17187, 17989, 18787, 19580, 20364, 21139, 21903,
    22653, 23388, 24107, 24806, 25486, 26143, 26777, 27386,
    27968, 28523, 29048, 29543, 30006, 30436, 30832, 31194,
    31520, 31809, 32062, 32276, 32452, 32590, 32688, 32747,
    32767, 32747, 32688, 32590, 32452, 32276, 32062, 31809,
    31520, 31194, 30832, 30436, 30006, 29543, 29048, 28523,
    27968, 27386, 26777, 26143, 25486, 24806, 24107, 23388,
    22653, 21903, 21139, 20364, 19580, 18787, 17989, 17187,
    16384, 15580, 14778, 13980, 13187, 12403, 11628, 10864,
    10114, 9379, 8660, 7961, 7281, 6624, 5990, 5381,
    4799, 4244, 3719, 3224, 2761, 2331, 1935, 1573,
    1247, 958, 705, 491, 315, 177, 79, 20
};


/* ============================================================
 * PRECOMPUTED FFT TWIDDLE FACTORS — Q15
 *
 * W(k) = cos(2*pi*k/128) - j*sin(2*pi*k/128)
 * ============================================================ */

static const int16_t twiddleRealQ15[DSP_FFT_HALF] =
{
    32767, 32728, 32609, 32412, 32137, 31785, 31356, 30852,
    30273, 29621, 28898, 28105, 27245, 26319, 25329, 24279,
    23170, 22005, 20787, 19519, 18204, 16846, 15446, 14010,
    12539, 11039, 9512, 7962, 6393, 4808, 3212, 1608,
    0, -1608, -3212, -4808, -6393, -7962, -9512, -11039,
    -12539, -14010, -15446, -16846, -18204, -19519, -20787, -22005,
    -23170, -24279, -25329, -26319, -27245, -28105, -28898, -29621,
    -30273, -30852, -31356, -31785, -32137, -32412, -32609, -32728
};

static const int16_t twiddleImagQ15[DSP_FFT_HALF] =
{
    0, -1608, -3212, -4808, -6393, -7962, -9512, -11039,
    -12539, -14010, -15446, -16846, -18204, -19519, -20787, -22005,
    -23170, -24279, -25329, -26319, -27245, -28105, -28898, -29621,
    -30273, -30852, -31356, -31785, -32137, -32412, -32609, -32728,
    -32767, -32728, -32609, -32412, -32137, -31785, -31356, -30852,
    -30273, -29621, -28898, -28105, -27245, -26319, -25329, -24279,
    -23170, -22005, -20787, -19519, -18204, -16846, -15446, -14010,
    -12539, -11039, -9512, -7962, -6393, -4808, -3212, -1608
};


/* ============================================================
 * 128-POINT BIT REVERSAL LOOKUP TABLE
 * ============================================================ */

static const uint8_t bitReverseTable[DSP_FFT_SIZE] =
{
    0, 64, 32, 96, 16, 80, 48, 112,
    8, 72, 40, 104, 24, 88, 56, 120,
    4, 68, 36, 100, 20, 84, 52, 116,
    12, 76, 44, 108, 28, 92, 60, 124,
    2, 66, 34, 98, 18, 82, 50, 114,
    10, 74, 42, 106, 26, 90, 58, 122,
    6, 70, 38, 102, 22, 86, 54, 118,
    14, 78, 46, 110, 30, 94, 62, 126,
    1, 65, 33, 97, 17, 81, 49, 113,
    9, 73, 41, 105, 25, 89, 57, 121,
    5, 69, 37, 101, 21, 85, 53, 117,
    13, 77, 45, 109, 29, 93, 61, 125,
    3, 67, 35, 99, 19, 83, 51, 115,
    11, 75, 43, 107, 27, 91, 59, 123,
    7, 71, 39, 103, 23, 87, 55, 119,
    15, 79, 47, 111, 31, 95, 63, 127
};


/* ============================================================
 * INTERNAL DSP STATE
 * ============================================================ */

/* Non-reentrant workspace: DSP_ProcessFrame has one owner task. */
static int16_t fftReal[DSP_FFT_SIZE];
static int16_t fftImag[DSP_FFT_SIZE];
static int16_t stageSamples[DSP_FFT_SIZE];
volatile uint32_t dspLpfCycles, dspDcCycles, dspWindowCycles;
volatile uint32_t dspFftCycles, dspMagnitudeCycles;

/* Active filter configuration */
static DSP_BiquadQ30_t activeBiquad;

static uint8_t lpfEnabled = 0u;
static uint8_t dspInitialized = 0u;

/*
 * Transposed Direct Form II states.
 *
 * Both states use Q45:
 *
 * Q2.30 coefficient * Q15 input = Q45
 */
static int64_t filterState1Q45 = 0;
static int64_t filterState2Q45 = 0;

/*
 * Slow DC estimator.
 *
 * State representation: Q31.
 *
 * Update time constant: approximately 16384 samples.
 * This removes slow offset drift without subtracting
 * the complete mean of every individual FFT frame.
 */
/* The recurrence remains between its Q31 input and old state. */
static int32_t dcEstimateQ31 = 0;

/* ADC full-scale peak voltage in mV */
static uint32_t fullScalePeak_mV = 1024u;

/* Diagnostic counters */
static DSP_Diagnostics_t dspDiagnostics;


/* ============================================================
 * SIGNED ROUNDING HELPERS
 * ============================================================ */

/*
 * Symmetric rounding before signed division by 2^shift.
 * Avoids relying on implementation-defined negative
 * right-shift behaviour.
 */
#if ((-1 >> 1) != -1)
static int64_t roundShiftSigned(int64_t value, uint8_t shift)
{
    uint64_t magnitude;
    uint64_t divisor;
    uint64_t half;

    if (shift == 0u)
    {
        return value;
    }

    magnitude = (value >= 0)
        ? (uint64_t)value
        : ((uint64_t)(-(value + 1LL)) + 1ULL);

    divisor = 1ULL << shift;
    half = divisor >> 1u;

    magnitude = (magnitude + half) >> shift;

    return (value >= 0)
        ? (int64_t)magnitude
        : -(int64_t)magnitude;
}


#endif

/* The FFT twiddles satisfy |wr|+|wi| <= 46340. Thus the signed
 * complex product is bounded by 46340*32768 < INT32_MAX. */
#if ((-1 >> 1) != -1)
static int32_t roundShiftSigned32(int32_t value, uint8_t shift)
{
    uint32_t mag = (value >= 0) ? (uint32_t)value : (0u - (uint32_t)value);
    mag = (mag + (1u << (shift - 1u))) >> shift;
    return value >= 0 ? (int32_t)mag : -(int32_t)mag;
}

#endif

/* ============================================================
 * FILTER COEFFICIENT STABILITY VALIDATION
 *
 * Denominator:
 *
 * 1 + a1*z^-1 + a2*z^-2
 *
 * Strict second-order Jury stability conditions:
 *
 * 1 + a1 + a2 > 0
 * 1 - a1 + a2 > 0
 * 1 - a2 > 0
 * ============================================================ */

static uint8_t validateBiquad(const DSP_BiquadQ30_t *c)
{
    int64_t one;
    int64_t p1;
    int64_t p2;
    int64_t p3;

    if (c == NULL)
    {
        return 0u;
    }

    one = (1LL << DSP_Q30_SHIFT);

    p1 = one + (int64_t)c->a1 + (int64_t)c->a2;
    p2 = one - (int64_t)c->a1 + (int64_t)c->a2;
    p3 = one - (int64_t)c->a2;

    if ((p1 <= 0) || (p2 <= 0) || (p3 <= 0))
    {
        return 0u;
    }

    return 1u;
}


/* ============================================================
 * TRANSPOSED DIRECT FORM II BIQUAD
 *
 * All products use 64-bit intermediates.
 *
 * Inputs and output: Q15
 * Coefficients: Q2.30
 * Delay states: Q45
 *
 * H(z) = (b0 + b1*z^-1 + b2*z^-2)
 *        --------------------------------
 *        (1 + a1*z^-1 + a2*z^-2)
 * ============================================================ */

static int16_t processBiquad(int16_t input)
{
    int64_t accumulator;
    int32_t outputQ15;

    int16_t output;

    accumulator =
        ((int64_t)activeBiquad.b0 * input)
        + filterState1Q45;

    /* At most five coefficient*Q15 terms, each bounded by 2^46.
     * The rounding bias cannot overflow int64_t; the result fits int32_t.
     * Arithmetic shift + bias preserves symmetric rounding, including ties. */
#if ((-1 >> 1) == -1)
    outputQ15 = (int32_t)((accumulator + (1LL << 29) - (accumulator < 0)) >> 30);
#else
    outputQ15 = (int32_t)roundShiftSigned(accumulator, DSP_Q30_SHIFT);
#endif

    if (outputQ15 > INT16_MAX)
    {
        ++dspDiagnostics.filterSaturationCount;
        output = INT16_MAX;
    }
    else if (outputQ15 < INT16_MIN)
    {
        ++dspDiagnostics.filterSaturationCount;
        output = INT16_MIN;
    }
    else output = (int16_t)outputQ15;

    /* Update first delay state */
    filterState1Q45 =
        ((int64_t)activeBiquad.b1 * input)
        - ((int64_t)activeBiquad.a1 * output)
        + filterState2Q45;

    /* Update second delay state */
    filterState2Q45 =
        ((int64_t)activeBiquad.b2 * input)
        - ((int64_t)activeBiquad.a2 * output);

    return output;
}


/* ============================================================
 * SLOW DC ESTIMATOR
 * ============================================================ */

static int16_t removeDCOffset(int16_t input)
{
    const int32_t targetQ31 = (int32_t)input * 65536;
    const int32_t old = dcEstimateQ31;
    int32_t step, corrected;

    /* The signed difference can exceed INT32_MAX. Unsigned subtraction
     * computes its exact magnitude (<= UINT32_MAX), then restores sign
     * after division. This preserves C's truncation toward zero. */
    if (targetQ31 >= old)
        step = (int32_t)(((uint32_t)targetQ31 - (uint32_t)old) >> DSP_DC_ESTIMATOR_SHIFT);
    else
        step = -(int32_t)(((uint32_t)old - (uint32_t)targetQ31) >> DSP_DC_ESTIMATOR_SHIFT);

    /* The update lies between old and target, both int32_t. */
    dcEstimateQ31 = old + step;
    corrected = (int32_t)input - dcEstimateQ31 / 65536;
    if (corrected > INT16_MAX) return INT16_MAX;
    if (corrected < INT16_MIN) return INT16_MIN;
    return (int16_t)corrected;
}

/* ============================================================
 * INTEGER SQUARE ROOT
 *
 * Exact floor(sqrt(value)).
 * No floating-point operations.
 * ============================================================ */

static uint32_t isqrt32(uint32_t value)
{
    uint32_t result = 0u;
    uint32_t bit;
    if (value == 0u) return 0u;
#if defined(__GNUC__) && (UINT_MAX == UINT32_MAX)
    /* Start at the highest even-numbered set-bit position; CLZ on M3. */
    bit = 1u << ((31u - (uint32_t)__builtin_clz((unsigned int)value)) & ~1u);
#else
    bit = 1UL << 30u;
    while (bit > value) bit >>= 2u;
#endif

    while (bit != 0u)
    {
        if (value >= (result + bit))
        {
            value -= result + bit;
            result = (result >> 1u) + bit;
        }
        else
        {
            result >>= 1u;
        }

        bit >>= 2u;
    }

    return result;
}


/* ============================================================
 * FIXED-POINT RADIX-2 DIT FFT
 *
 * 128 points, 7 stages.
 *
 * Every stage applies 1-bit scaling.
 *
 * Total FFT scaling = 1/128.
 * ============================================================ */

/* All arguments here are bounded by the Q15 butterfly products
 * (abs <= 46340*32768) or sums/differences (abs <= 65535).
 * Bias cannot overflow int32_t. Arithmetic shift on GCC/ARM gives
 * exactly symmetric nearest rounding, including negative ties.
 * Retain portable fallback for a compiler with logical signed shifts. */
static inline int32_t fftRound15(int32_t x)
{
#if ((-1 >> 1) == -1)
    return (x + 16384 - (x < 0)) >> 15;
#else
    return roundShiftSigned32(x, 15u);
#endif
}

static inline int32_t fftRoundHalf(int32_t x)
{
#if ((-1 >> 1) == -1)
    return (x + 1 - (x < 0)) >> 1;
#else
    return roundShiftSigned32(x, 1u);
#endif
}

/* Exact round(x * 32767 / 32768), not an ideal unity multiply.
 * For |x| <= 16384 the result is x (ties away from zero).
 * Above that threshold the result moves one LSB toward zero.
 * Output range [-32767, 32766] also guarantees that a rounded
 * half-sum/difference with any Q15 input fits Q15 without saturation. */
static inline int32_t fftScale32767(int32_t x)
{
    return x - (x > 16384) + (x < -16384);
}

static inline int32_t fftSat32(int32_t x, uint32_t *sat)
{
    if (x > INT16_MAX) { ++*sat; return INT16_MAX; }
    if (x < INT16_MIN) { ++*sat; return INT16_MIN; }
    return x;
}

/* Unit-axis twiddles have a restricted output range, so the four
 * scaled outputs cannot overflow. The generic path retains all six
 * saturation checks, including the intermediate complex product. */
static inline void fftAxisButterfly(uint32_t e, uint32_t o,
                                   int32_t tr, int32_t ti)
{
    int32_t er = fftReal[e], ei = fftImag[e];
    fftReal[e] = (int16_t)fftRoundHalf(er + tr);
    fftImag[e] = (int16_t)fftRoundHalf(ei + ti);
    fftReal[o] = (int16_t)fftRoundHalf(er - tr);
    fftImag[o] = (int16_t)fftRoundHalf(ei - ti);
}

static void executeFFT128(void)
{
    uint32_t base, half, j, step, e, o;
    uint32_t sat = 0u;
    int32_t er, ei, or_, oi, tr, ti, wr, wi;

    /* Stage 1: DSP_ProcessFrame always initializes fftImag to zero.
     * No imaginary work or saturation is needed at this stage. */
    for (base = 0u; base < DSP_FFT_SIZE; base += 2u)
    {
        er = fftReal[base];
        tr = fftScale32767(fftReal[base + 1u]);
        fftReal[base] = (int16_t)fftRoundHalf(er + tr);
        fftReal[base + 1u] = (int16_t)fftRoundHalf(er - tr);
    }

    /* Stages 2..7. Process all butterflies with the same twiddle
     * together. Butterflies within a stage are disjoint; reordering
     * them does not change rounding or the saturation count. */
    for (half = 2u, step = DSP_FFT_HALF / 2u;
         half <= DSP_FFT_HALF; half <<= 1u, step >>= 1u)
    {
        /* W(0) = 32767 + j0. */
        for (e = 0u; e < DSP_FFT_SIZE; e += 2u * half)
        {
            o = e + half;
            tr = fftScale32767(fftReal[o]);
            ti = fftScale32767(fftImag[o]);
            fftAxisButterfly(e, o, tr, ti);
        }

        /* W(32) = 0 - j32767. Preserve quantized scaling exactly. */
        for (e = half / 2u; e < DSP_FFT_SIZE; e += 2u * half)
        {
            o = e + half;
            tr = fftScale32767(fftImag[o]);
            ti = -fftScale32767(fftReal[o]);
            fftAxisButterfly(e, o, tr, ti);
        }

        for (j = 1u; j < half; ++j)
        {
            if (j == half / 2u) continue;
            wr = twiddleRealQ15[j * step];
            wi = twiddleImagQ15[j * step];
            for (e = j; e < DSP_FFT_SIZE; e += 2u * half)
            {
                o = e + half;
                er = fftReal[e]; ei = fftImag[e];
                or_ = fftReal[o]; oi = fftImag[o];
                tr = fftSat32(fftRound15(wr * or_ - wi * oi), &sat);
                ti = fftSat32(fftRound15(wr * oi + wi * or_), &sat);
                fftReal[e] = (int16_t)fftSat32(fftRoundHalf(er + tr), &sat);
                fftImag[e] = (int16_t)fftSat32(fftRoundHalf(ei + ti), &sat);
                fftReal[o] = (int16_t)fftSat32(fftRoundHalf(er - tr), &sat);
                fftImag[o] = (int16_t)fftSat32(fftRoundHalf(ei - ti), &sat);
            }
        }
    }
    dspDiagnostics.fftSaturationCount += sat;
}


/* ============================================================
 * CALIBRATED SPECTRAL MAGNITUDE CONVERSION
 *
 * DC and Nyquist:
 *     A = |Xscaled| * N / sum(window)
 *
 * Interior positive-frequency bins:
 *     A = |Xscaled| * 2*N / sum(window)
 *
 * Window sum is represented in Q15.
 * ============================================================ */

static uint16_t magnitudeToMilliVoltsQ4(
    uint32_t magnitude,
    uint8_t bin)
{
    /* Original denominator = 64 * 32767. Cancel the common factor
     * of 64 and preserve nearest rounding (odd denominator). The
     * endpoint/interior scales after cancellation are 32/64.
     * Check the exact saturation threshold BEFORE narrowing the product.
     * This preserves behavior for every uint32_t calibration value. */
    const uint32_t shift = ((bin == 0u) || (bin == DSP_FFT_HALF)) ? 5u : 6u;
    const uint64_t product = (uint64_t)magnitude * fullScalePeak_mV;
    const uint32_t limit = (65536u * 32767u - 16384u) >> shift;
    if (product > limit)
    {
        ++dspDiagnostics.fftSaturationCount;
        return UINT16_MAX;
    }
    return (uint16_t)((((uint32_t)product << shift) + 16383u) / 32767u);
}

/* ============================================================
 * PUBLIC API
 * ============================================================ */

/* ------------------------------------------------------------
 * Initialize DSP engine
 * ----------------------------------------------------------- */

DSP_Status_t DSP_Init(void)
{
    uint16_t i;

    /* Identity filter until PC supplies Butterworth coefficients */
    activeBiquad.b0 = (int32_t)(1L << DSP_Q30_SHIFT);
    activeBiquad.b1 = 0;
    activeBiquad.b2 = 0;

    activeBiquad.a1 = 0;
    activeBiquad.a2 = 0;

    lpfEnabled = 0u;

    fullScalePeak_mV = 1024u;

    DSP_ResetFilterState();

    for (i = 0u; i < DSP_FFT_SIZE; i++)
    {
        fftReal[i] = 0;
        fftImag[i] = 0;
    }

    DSP_ClearDiagnostics();

    dspInitialized = 1u;

    return DSP_STATUS_OK;
}


/* ------------------------------------------------------------
 * Configure LPF
 *
 * Call only between DSP_ProcessFrame() invocations.
 * Configuration ownership and frame-boundary updates are
 * coordinated by the application task.
 * ----------------------------------------------------------- */

DSP_Status_t DSP_SetLPFConfig(
    const DSP_BiquadQ30_t *coefficients,
    uint8_t enable)
{
    if (dspInitialized == 0u)
    {
        return DSP_STATUS_PROCESSING_ERROR;
    }

    if (enable > 1u)
    {
        return DSP_STATUS_INVALID_CONFIGURATION;
    }

    if (coefficients != NULL)
    {
        if (validateBiquad(coefficients) == 0u)
        {
            return DSP_STATUS_INVALID_FILTER;
        }

        activeBiquad = *coefficients;
    }
    else if (enable != 0u)
    {
        return DSP_STATUS_INVALID_ARGUMENT;
    }

    /* The bypass path no longer advances the biquad. Start from
     * zero state on either mode transition; repeated identical enables
     * preserve the active filter history. DC history stays independent. */
    if (lpfEnabled != enable)
    {
        DSP_ResetBiquadState();
    }
    lpfEnabled = enable;

    return DSP_STATUS_OK;
}


/* ------------------------------------------------------------
 * Set ADC-to-millivolt calibration
 *
 * fullScalePeak_mV represents the physical voltage
 * corresponding to a Q15 peak amplitude of 32768.
 * ----------------------------------------------------------- */

DSP_Status_t DSP_SetCalibration(
    uint32_t newFullScalePeak_mV)
{
    if (newFullScalePeak_mV == 0u)
    {
        return DSP_STATUS_INVALID_ARGUMENT;
    }

    fullScalePeak_mV = newFullScalePeak_mV;

    return DSP_STATUS_OK;
}


/* ------------------------------------------------------------
 * Reset persistent filter states
 * ----------------------------------------------------------- */

void DSP_ResetBiquadState(void)
{
    filterState1Q45 = 0;
    filterState2Q45 = 0;
}

void DSP_ResetFilterState(void)
{
    DSP_ResetBiquadState();
    dcEstimateQ31 = 0;
}


/* ------------------------------------------------------------
 * Process one complete 128-sample frame
 * ----------------------------------------------------------- */

DSP_Status_t DSP_ProcessFrame(
    const int16_t input_q15[APP_FFT_SIZE],
    DSP_Spectrum_t *spectrum)
{
    uint16_t i;

    int16_t sample;
    uint32_t started;
    int16_t windowedSample;

    uint16_t destinationIndex;

    if ((input_q15 == NULL) || (spectrum == NULL))
    {
        dspDiagnostics.invalidFrameCount++;
        return DSP_STATUS_INVALID_ARGUMENT;
    }

    if (dspInitialized == 0u)
    {
        dspDiagnostics.invalidFrameCount++;
        return DSP_STATUS_PROCESSING_ERROR;
    }

    /* Separate passes allow coarse DWT profiling without timestamping
     * every sample. Each persistent recurrence sees identical input order. */
    started = PERF_GetCycleCount();
    if (lpfEnabled != 0u)
    {
        for (i = 0u; i < APP_FFT_SIZE; ++i)
        {
            sample = input_q15[i];
            if ((sample == INT16_MAX) || (sample == INT16_MIN))
                dspDiagnostics.inputClippingCount++;
            stageSamples[i] = processBiquad(sample);
        }
    }
    else
    {
        /* True bypass: no Q30 biquad arithmetic or state updates. */
        for (i = 0u; i < APP_FFT_SIZE; ++i)
        {
            sample = input_q15[i];
            if ((sample == INT16_MAX) || (sample == INT16_MIN))
                dspDiagnostics.inputClippingCount++;
            stageSamples[i] = sample;
        }
    }
    dspLpfCycles = PERF_GetCycleCount() - started;
    started = PERF_GetCycleCount();
    for (i = 0u; i < APP_FFT_SIZE; ++i)
        stageSamples[i] = removeDCOffset(stageSamples[i]);
    dspDcCycles = PERF_GetCycleCount() - started;
    started = PERF_GetCycleCount();
    for (i = 0u; i < APP_FFT_SIZE; ++i)
    {
        /* Hann coefficients are in [0,32767]; rounded product of any
         * Q15 sample and such a coefficient is always in Q15 range. */
        windowedSample = (int16_t)fftRound15((int32_t)stageSamples[i] * hannWindowQ15[i]);
        destinationIndex = bitReverseTable[i];
        fftReal[destinationIndex] = windowedSample;
        fftImag[destinationIndex] = 0;
    }
    dspWindowCycles = PERF_GetCycleCount() - started;
    started = PERF_GetCycleCount();
    executeFFT128();
    dspFftCycles = PERF_GetCycleCount() - started;
    started = PERF_GetCycleCount();

    /* ------------------------------------------
     * Stage 3: 65-bin magnitude extraction
     * ----------------------------------------- */

    for (i = 0u; i < APP_SPECTRUM_BINS; i++)
    {
        int32_t realValue;
        int32_t imagValue;

        uint32_t magnitudeSquared;

        uint32_t magnitude;

        realValue = fftReal[i];
        imagValue = fftImag[i];

        magnitudeSquared =
            ((uint32_t)(realValue * realValue))
            +
            ((uint32_t)(imagValue * imagValue));

        /* Maximum possible value fits uint32_t */
        magnitude = isqrt32((uint32_t)magnitudeSquared);

        spectrum->bins_mV_q4[i] = magnitudeToMilliVoltsQ4(
            magnitude,
            (uint8_t)i
        );
    }

    dspMagnitudeCycles = PERF_GetCycleCount() - started;
    return DSP_STATUS_OK;
}


/* ------------------------------------------------------------
 * Retrieve DSP diagnostics
 * ----------------------------------------------------------- */

void DSP_GetDiagnostics(
    DSP_Diagnostics_t *diagnostics)
{
    uint16_t i;

    if (diagnostics == NULL)
    {
        return;
    }

    diagnostics->inputClippingCount =
        dspDiagnostics.inputClippingCount;

    diagnostics->filterSaturationCount =
        dspDiagnostics.filterSaturationCount;

    diagnostics->fftSaturationCount =
        dspDiagnostics.fftSaturationCount;

    diagnostics->invalidFrameCount =
        dspDiagnostics.invalidFrameCount;

    (void)i;
}


/* ------------------------------------------------------------
 * Clear diagnostic counters
 * ----------------------------------------------------------- */

void DSP_ClearDiagnostics(void)
{
    dspDiagnostics.inputClippingCount = 0u;
    dspDiagnostics.filterSaturationCount = 0u;
    dspDiagnostics.fftSaturationCount = 0u;
    dspDiagnostics.invalidFrameCount = 0u;
}


/* [] END OF FILE */
