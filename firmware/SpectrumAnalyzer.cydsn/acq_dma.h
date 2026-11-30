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



#ifndef ACQ_DMA_H
#define ACQ_DMA_H

#include <stdint.h>

#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"

/* DMA buffer identifiers */
#define ACQ_DMA_BUFFER_PING       0u
#define ACQ_DMA_BUFFER_PONG       1u

/* Frame completion information passed from ISR to DSP task */
typedef struct
{
    uint8_t bufferIndex;
    uint32_t sequence;
    uint32_t generation;

} ACQ_DMA_FrameEvent_t;

/* DMA initialization status */
typedef enum
{
    ACQ_DMA_STATUS_OK = 0,
    ACQ_DMA_STATUS_QUEUE_FAILED,
    ACQ_DMA_STATUS_CHANNEL_FAILED,
    ACQ_DMA_STATUS_TD_FAILED,
    ACQ_DMA_STATUS_CONFIGURATION_FAILED,
    ACQ_DMA_STATUS_INVALID_SAMPLE_RATE,
    ACQ_DMA_STATUS_ACQUISITION_RUNNING,
    ACQ_DMA_STATUS_DMA_TIMEOUT

} ACQ_DMA_Status_t;

/* Initialize DMA channel, descriptors and RTOS synchronization */
ACQ_DMA_Status_t ACQ_DMA_Init(void);

/* Start acquisition once after scheduler startup. */
void ACQ_DMA_Start(void);

uint32_t ACQ_DMA_GetSampleRate(void);

/* DSP task only: pause clock, preserve DMA descriptors, discard transition. */
ACQ_DMA_Status_t ACQ_DMA_ChangeRate(uint32_t sampleRateHz);
uint32_t ACQ_DMA_GetTransitionDropCount(void);

/* Obtain the queue containing completed frame events */
QueueHandle_t ACQ_DMA_GetFrameQueue(void);

/* Copy a completed DMA buffer into private processing memory */
BaseType_t ACQ_DMA_CopyBuffer(
    const ACQ_DMA_FrameEvent_t *event,
    uint16_t destination[APP_ADC_BLOCK_SAMPLES]
);

/* Diagnostic counter */
uint32_t ACQ_DMA_GetNotificationDropCount(void);

uint32_t ACQ_DMA_GetBufferOverrunCount(void);

#endif /* ACQ_DMA_H */



/* [] END OF FILE */
