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


#include "project.h"

#include <stdint.h>
#include <limits.h>

#include "FreeRTOS.h"
#include "task.h"

#include "perf_monitor.h"


/* ============================================================
 * CORTEX-M3 DWT REGISTER DEFINITIONS
 * ============================================================ */

#define PERF_DEMCR_ADDRESS       0xE000EDFCUL
#define PERF_DWT_CTRL_ADDRESS    0xE0001000UL
#define PERF_DWT_CYCCNT_ADDRESS  0xE0001004UL

#define PERF_REG32(address) \
    (*(volatile uint32_t *)(uintptr_t)(address))

#define PERF_DEMCR_TRCENA        (1UL << 24)
#define PERF_DWT_NOCYCCNT        (1UL << 25)
#define PERF_DWT_CYCCNTENA       (1UL << 0)

/* Update rate measurement interval: approximately one second */
#define PERF_UPDATE_WINDOW_US    1000000ULL

/* Debug pulse width in microseconds */
#define PERF_DEBUG_PULSE_US     2u


/* ============================================================
 * PRIVATE STATE
 * ============================================================ */

static PERF_Metrics_t perfMetrics;

static uint32_t dspStartCycle = 0u;
static uint8_t dspTimingActive = 0u;

static uint32_t updateWindowStartCycle = 0u;
static uint32_t updateWindowFrameCount = 0u;
static uint8_t updateWindowActive = 0u;


/* ============================================================
 * INTERNAL HELPERS
 * ============================================================ */

static uint32_t PERF_ConvertCyclesToUs(uint32_t cycles)
{
    uint64_t result;

    if (perfMetrics.cpuClockHz == 0u)
    {
        return 0u;
    }

    result =
        ((uint64_t)cycles * 1000000ULL)
        / perfMetrics.cpuClockHz;

    if (result > UINT32_MAX)
    {
        return UINT32_MAX;
    }

    return (uint32_t)result;
}


static uint32_t PERF_CalculateScore(
    uint32_t samplingRateHz,
    uint32_t updateRateHz)
{
    uint64_t score;

    score =
        (uint64_t)samplingRateHz
        * (uint64_t)updateRateHz;

    if (score > UINT32_MAX)
    {
        return UINT32_MAX;
    }

    return (uint32_t)score;
}


/* ============================================================
 * INITIALIZATION
 * ============================================================ */

PERF_Status_t PERF_Init(uint32_t cpuClockHz)
{
    uint32_t control;

    if (cpuClockHz == 0u)
    {
        return PERF_STATUS_INVALID_CLOCK;
    }

    /* Reset module state */
    perfMetrics.cpuClockHz = cpuClockHz;

    perfMetrics.dspCyclesLast = 0u;
    perfMetrics.dspTimeUsLast = 0u;

    perfMetrics.dspCyclesMax = 0u;
    perfMetrics.dspTimeUsMax = 0u;

    perfMetrics.samplingRateHz = 0u;
    perfMetrics.updateRateHz = 0u;
    perfMetrics.performanceScore = 0u;

    perfMetrics.totalSpectraGenerated = 0u;
    perfMetrics.dwtAvailable = 0u;

    dspStartCycle = 0u;
    dspTimingActive = 0u;

    updateWindowStartCycle = 0u;
    updateWindowFrameCount = 0u;
    updateWindowActive = 0u;

    Pin_Debug_Write(0u);

    /*
     * Enable the Cortex-M3 trace subsystem.
     */
    PERF_REG32(PERF_DEMCR_ADDRESS) |= PERF_DEMCR_TRCENA;

    /*
     * Check whether the cycle counter is implemented.
     */
    control = PERF_REG32(PERF_DWT_CTRL_ADDRESS);

    if ((control & PERF_DWT_NOCYCCNT) != 0u)
    {
        return PERF_STATUS_DWT_UNAVAILABLE;
    }

    /*
     * Reset the cycle counter.
     */
    PERF_REG32(PERF_DWT_CYCCNT_ADDRESS) = 0u;

    /*
     * Enable CYCCNT.
     */
    PERF_REG32(PERF_DWT_CTRL_ADDRESS) =
        control | PERF_DWT_CYCCNTENA;

    /*
     * Verify that it was enabled.
     */
    control = PERF_REG32(PERF_DWT_CTRL_ADDRESS);

    if ((control & PERF_DWT_CYCCNTENA) == 0u)
    {
        return PERF_STATUS_DWT_UNAVAILABLE;
    }

    perfMetrics.dwtAvailable = 1u;

    return PERF_STATUS_OK;
}


/* ============================================================
 * CYCLE COUNTER
 * ============================================================ */

uint32_t PERF_GetCycleCount(void)
{
    if (perfMetrics.dwtAvailable == 0u)
    {
        return 0u;
    }

    return PERF_REG32(PERF_DWT_CYCCNT_ADDRESS);
}


/* ============================================================
 * DSP EXECUTION TIMING
 * ============================================================ */

void PERF_DspBegin(void)
{
    if (perfMetrics.dwtAvailable == 0u)
    {
        return;
    }

    dspStartCycle = PERF_GetCycleCount();
    dspTimingActive = 1u;
}


uint32_t PERF_DspEnd(void)
{
    uint32_t endCycle;
    uint32_t elapsedCycles;
    uint32_t elapsedUs;

    if ((perfMetrics.dwtAvailable == 0u) ||
        (dspTimingActive == 0u))
    {
        return 0u;
    }

    endCycle = PERF_GetCycleCount();

    /*
     * Unsigned subtraction safely handles one counter wrap.
     */
    elapsedCycles = endCycle - dspStartCycle;

    dspTimingActive = 0u;

    elapsedUs = PERF_ConvertCyclesToUs(elapsedCycles);

    taskENTER_CRITICAL();

    perfMetrics.dspCyclesLast = elapsedCycles;
    perfMetrics.dspTimeUsLast = elapsedUs;

    if (elapsedCycles > perfMetrics.dspCyclesMax)
    {
        perfMetrics.dspCyclesMax = elapsedCycles;
    }

    if (elapsedUs > perfMetrics.dspTimeUsMax)
    {
        perfMetrics.dspTimeUsMax = elapsedUs;
    }

    taskEXIT_CRITICAL();

    return elapsedCycles;
}


/* ============================================================
 * RECORD COMPLETED SPECTRUM
 * ============================================================ */

void PERF_RecordSpectrum(uint32_t samplingRateHz)
{
    uint32_t currentCycle;
    uint32_t elapsedCycles;

    if (samplingRateHz == 0u)
    {
        return;
    }

    currentCycle = PERF_GetCycleCount();

    taskENTER_CRITICAL();

    perfMetrics.samplingRateHz = samplingRateHz;

    perfMetrics.totalSpectraGenerated++;

    /*
     * Start a new update-rate measurement window.
     */
    if (updateWindowActive == 0u)
    {
        updateWindowStartCycle = currentCycle;
        updateWindowFrameCount = 0u;
        updateWindowActive = 1u;
    }
    else
    {
        updateWindowFrameCount++;

        /*
         * Unsigned subtraction also handles DWT wraparound.
         */
        elapsedCycles =
            currentCycle - updateWindowStartCycle;

        /*
         * Update rate is measured over approximately
         * one second of actual CPU clock cycles.
         */
        if ((uint64_t)elapsedCycles * 1000000ULL
            >= (uint64_t)perfMetrics.cpuClockHz
               * PERF_UPDATE_WINDOW_US)
        {
            if (elapsedCycles != 0u)
            {
                uint64_t calculatedRate;

                calculatedRate =
                    ((uint64_t)updateWindowFrameCount
                     * perfMetrics.cpuClockHz
                     + (elapsedCycles / 2u))
                    / elapsedCycles;

                if (calculatedRate > UINT32_MAX)
                {
                    calculatedRate = UINT32_MAX;
                }

                perfMetrics.updateRateHz =
                    (uint32_t)calculatedRate;

                perfMetrics.performanceScore =
                    PERF_CalculateScore(
                        samplingRateHz,
                        perfMetrics.updateRateHz
                    );
            }

            /*
             * Begin next measurement window.
             */
            updateWindowStartCycle = currentCycle;
            updateWindowFrameCount = 0u;
        }
    }

    taskEXIT_CRITICAL();

    /*
     * Generate one visible debug pulse per completed spectrum.
     *
     * This runs after DSP measurement has finished.
     */
    Pin_Debug_Write(1u);

    CyDelayUs(PERF_DEBUG_PULSE_US);

    Pin_Debug_Write(0u);
}


/* ============================================================
 * METRICS SNAPSHOT
 * ============================================================ */

void PERF_GetMetrics(PERF_Metrics_t *metrics)
{
    if (metrics == NULL)
    {
        return;
    }

    taskENTER_CRITICAL();

    *metrics = perfMetrics;

    taskEXIT_CRITICAL();
}


/* ============================================================
 * RESET METRICS
 * ============================================================ */

void PERF_ResetMetrics(void)
{
    uint32_t cpuClock = perfMetrics.cpuClockHz;
    uint8_t dwtStatus = perfMetrics.dwtAvailable;

    taskENTER_CRITICAL();

    perfMetrics.dspCyclesLast = 0u;
    perfMetrics.dspTimeUsLast = 0u;

    perfMetrics.dspCyclesMax = 0u;
    perfMetrics.dspTimeUsMax = 0u;

    perfMetrics.samplingRateHz = 0u;
    perfMetrics.updateRateHz = 0u;
    perfMetrics.performanceScore = 0u;

    perfMetrics.totalSpectraGenerated = 0u;

    updateWindowStartCycle = 0u;
    updateWindowFrameCount = 0u;
    updateWindowActive = 0u;

    dspTimingActive = 0u;

    perfMetrics.cpuClockHz = cpuClock;
    perfMetrics.dwtAvailable = dwtStatus;

    taskEXIT_CRITICAL();
}


/* [] END OF FILE */
