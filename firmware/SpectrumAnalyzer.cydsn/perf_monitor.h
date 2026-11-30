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


#ifndef PERF_MONITOR_H
#define PERF_MONITOR_H

#include <stdint.h>

/* Initialization status */
typedef enum
{
    PERF_STATUS_OK = 0,
    PERF_STATUS_INVALID_CLOCK,
    PERF_STATUS_DWT_UNAVAILABLE

} PERF_Status_t;


/* Performance snapshot */
typedef struct
{
    uint32_t cpuClockHz;

    uint32_t dspCyclesLast;
    uint32_t dspTimeUsLast;

    uint32_t dspCyclesMax;
    uint32_t dspTimeUsMax;

    uint32_t samplingRateHz;
    uint32_t updateRateHz;
    uint32_t performanceScore;

    uint32_t totalSpectraGenerated;

    uint8_t dwtAvailable;

} PERF_Metrics_t;


/* Initialize DWT and performance monitoring */
PERF_Status_t PERF_Init(uint32_t cpuClockHz);

/* Read current CPU cycle counter */
uint32_t PERF_GetCycleCount(void);

/* Start and finish DSP execution measurement */
void PERF_DspBegin(void);
uint32_t PERF_DspEnd(void);

/* Record a completed spectrum */
void PERF_RecordSpectrum(uint32_t samplingRateHz);

/* Get a consistent performance snapshot */
void PERF_GetMetrics(PERF_Metrics_t *metrics);

/* Reset performance measurements */
void PERF_ResetMetrics(void);

#endif /* PERF_MONITOR_H */


/* [] END OF FILE */
