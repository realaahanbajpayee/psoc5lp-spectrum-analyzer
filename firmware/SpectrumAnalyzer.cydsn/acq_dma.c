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

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include "app_config.h"
#include "acq_dma.h"

/* DMA Wizard configuration */
#define DMA_ADC_BYTES_PER_BURST       2u
#define DMA_ADC_REQUEST_PER_BURST     1u

#define DMA_ADC_SRC_BASE              (CYDEV_PERIPH_BASE)
#define DMA_ADC_DST_BASE              (CYDEV_SRAM_BASE)

/* DMA buffers: 128 samples, 16 bits per sample */
static volatile uint16_t adcPingBuffer[APP_ADC_BLOCK_SAMPLES]
    __attribute__((aligned(4)));

static volatile uint16_t adcPongBuffer[APP_ADC_BLOCK_SAMPLES]
    __attribute__((aligned(4)));

/* DMA channel and transaction descriptor handles */
static uint8_t DMA_ADC_Chan = DMA_INVALID_CHANNEL;

static uint8_t DMA_ADC_TD[APP_DMA_TD_COUNT] =
{
    DMA_INVALID_TD,
    DMA_INVALID_TD
};

/* FreeRTOS frame notification queue */
static QueueHandle_t frameQueue = NULL;

/* Acquisition state */
static volatile uint8_t nextBufferIndex = ACQ_DMA_BUFFER_PING;
static volatile uint32_t frameSequence = 0u;
static volatile uint32_t notificationDropCount = 0u;

static uint32_t activeSampleRateHz =
    APP_DEFAULT_SAMPLE_RATE_HZ;

static BaseType_t dmaInitialized = pdFALSE;
static BaseType_t acquisitionRunning = pdFALSE;

/* Buffer ownership and generation tracking */
static volatile uint32_t bufferGeneration[2] = {0u, 0u};

static volatile uint8_t bufferPending[2] = {0u, 0u};

/* Buffer overwritten before DSP copied it */
static volatile uint32_t bufferOverrunCount = 0u;
static volatile uint8_t discardNextFrame = 0u;
static volatile uint32_t transitionDropCount = 0u;

/* Custom DMA completion interrupt */
CY_ISR_PROTO(ACQ_DMA_CompletionISR);


/*-----------------------------------------------------------
 * DMA completion ISR
 *----------------------------------------------------------*/

CY_ISR(ACQ_DMA_CompletionISR)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    ACQ_DMA_FrameEvent_t event;

    uint8_t completedBuffer;
    uint8_t nextBuffer;

    completedBuffer = nextBufferIndex;

    nextBuffer = completedBuffer ^ 1u;

    /*
     * DMA is about to reuse the next buffer.
     *
     * If its previous completed frame has not been
     * copied yet, that frame is no longer safe.
     */
    if (bufferPending[nextBuffer] != 0u)
    {
        bufferOverrunCount++;

        bufferPending[nextBuffer] = 0u;

        /* Invalidate previously queued event */
        bufferGeneration[nextBuffer]++;
    }

    /*
     * Publish the newly completed buffer.
     */
    bufferGeneration[completedBuffer]++;

    bufferPending[completedBuffer] = 1u;

    event.bufferIndex = completedBuffer;

    event.sequence = frameSequence++;

    event.generation =
        bufferGeneration[completedBuffer];

    /* Prepare for the next DMA descriptor */
    nextBufferIndex = nextBuffer;

    if (discardNextFrame != 0u)
    {
        discardNextFrame--;
        bufferPending[completedBuffer] = 0u;
        transitionDropCount++;
        return;
    }

    /*
     * Notify DSP task.
     */
    if (xQueueSendFromISR(
            frameQueue,
            &event,
            &xHigherPriorityTaskWoken) != pdPASS)
    {
        notificationDropCount++;

        /* No consumer will receive this frame */
        bufferPending[completedBuffer] = 0u;
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}


/*-----------------------------------------------------------
 * Internal cleanup
 *----------------------------------------------------------*/

static void ACQ_DMA_Cleanup(void)
{
    if (DMA_ADC_Chan != DMA_INVALID_CHANNEL)
    {
        (void)CyDmaChDisable(DMA_ADC_Chan);

        if (DMA_ADC_TD[0] != DMA_INVALID_TD)
        {
            CyDmaTdFree(DMA_ADC_TD[0]);
            DMA_ADC_TD[0] = DMA_INVALID_TD;
        }

        if (DMA_ADC_TD[1] != DMA_INVALID_TD)
        {
            CyDmaTdFree(DMA_ADC_TD[1]);
            DMA_ADC_TD[1] = DMA_INVALID_TD;
        }

        (void)CyDmaChFree(DMA_ADC_Chan);
        DMA_ADC_Chan = DMA_INVALID_CHANNEL;
    }

    if (frameQueue != NULL)
    {
        vQueueDelete(frameQueue);
        frameQueue = NULL;
    }

    dmaInitialized = pdFALSE;
}

static uint8_t ACQ_DMA_CalculateDivider(
    uint32_t sampleRateHz,
    uint16_t *divider)
{
    uint32_t masterClockHz;
    uint32_t calculatedDivider;

    if (divider == NULL)
    {
        return 0u;
    }

    switch (sampleRateHz)
    {
        case APP_SAMPLE_RATE_10K_HZ:
        case APP_SAMPLE_RATE_25K_HZ:
        case APP_SAMPLE_RATE_50K_HZ:
        case APP_SAMPLE_RATE_100K_HZ:
            break;

        default:
            return 0u;
    }

    masterClockHz = APP_SAMPLE_CLOCK_HZ;

    if ((sampleRateHz == 0u) ||
        ((masterClockHz % sampleRateHz) != 0u))
    {
        return 0u;
    }

    calculatedDivider = masterClockHz / sampleRateHz;

    if ((calculatedDivider == 0u) ||
        (calculatedDivider > UINT16_MAX))
    {
        return 0u;
    }

    *divider = (uint16_t)calculatedDivider;

    return 1u;
}


/*-----------------------------------------------------------
 * Initialize DMA and FreeRTOS synchronization
 *----------------------------------------------------------*/

ACQ_DMA_Status_t ACQ_DMA_Init(void)
{
    cystatus dmaStatus;

    if (dmaInitialized == pdTRUE)
    {
        return ACQ_DMA_STATUS_OK;
    }

    /* Create queue before enabling DMA completion interrupts */
    frameQueue = xQueueCreate(
        APP_FRAME_QUEUE_LENGTH,
        sizeof(ACQ_DMA_FrameEvent_t)
    );

    if (frameQueue == NULL)
    {
        return ACQ_DMA_STATUS_QUEUE_FAILED;
    }

    /* Initialize DMA channel */
    DMA_ADC_Chan = DMA_ADC_DmaInitialize(
        DMA_ADC_BYTES_PER_BURST,
        DMA_ADC_REQUEST_PER_BURST,
        HI16(DMA_ADC_SRC_BASE),
        HI16(DMA_ADC_DST_BASE)
    );

    if (DMA_ADC_Chan == DMA_INVALID_CHANNEL)
    {
        ACQ_DMA_Cleanup();
        return ACQ_DMA_STATUS_CHANNEL_FAILED;
    }

    /* Allocate both transaction descriptors */
    DMA_ADC_TD[0] = CyDmaTdAllocate();

    if (DMA_ADC_TD[0] == DMA_INVALID_TD)
    {
        ACQ_DMA_Cleanup();
        return ACQ_DMA_STATUS_TD_FAILED;
    }

    DMA_ADC_TD[1] = CyDmaTdAllocate();

    if (DMA_ADC_TD[1] == DMA_INVALID_TD)
    {
        ACQ_DMA_Cleanup();
        return ACQ_DMA_STATUS_TD_FAILED;
    }
    
    bufferGeneration[0] = 0u;
    bufferGeneration[1] = 0u;

    bufferPending[0] = 0u;
    bufferPending[1] = 0u;

    bufferOverrunCount = 0u;

    /* TD0: ADC -> Ping, then TD1 */
    dmaStatus = CyDmaTdSetConfiguration(
        DMA_ADC_TD[0],
        APP_ADC_BUFFER_BYTES,
        DMA_ADC_TD[1],
        DMA_ADC__TD_TERMOUT_EN | CY_DMA_TD_INC_DST_ADR
    );

    if (dmaStatus != CYRET_SUCCESS)
    {
        ACQ_DMA_Cleanup();
        return ACQ_DMA_STATUS_CONFIGURATION_FAILED;
    }

    /* TD1: ADC -> Pong, then TD0 */
    dmaStatus = CyDmaTdSetConfiguration(
        DMA_ADC_TD[1],
        APP_ADC_BUFFER_BYTES,
        DMA_ADC_TD[0],
        DMA_ADC__TD_TERMOUT_EN | CY_DMA_TD_INC_DST_ADR
    );

    if (dmaStatus != CYRET_SUCCESS)
    {
        ACQ_DMA_Cleanup();
        return ACQ_DMA_STATUS_CONFIGURATION_FAILED;
    }

    /* Assign source and destination addresses */

    CyDmaTdSetAddress(
        DMA_ADC_TD[0],
        LO16((uint32)ADC_SAR_1_SAR_WRK0_PTR),
        LO16((uint32)&adcPingBuffer[0])
    );

    CyDmaTdSetAddress(
        DMA_ADC_TD[1],
        LO16((uint32)ADC_SAR_1_SAR_WRK0_PTR),
        LO16((uint32)&adcPongBuffer[0])
    );

    /* Select TD0 as the initial descriptor */
    dmaStatus = CyDmaChSetInitialTd(
        DMA_ADC_Chan,
        DMA_ADC_TD[0]
    );

    if (dmaStatus != CYRET_SUCCESS)
    {
        ACQ_DMA_Cleanup();
        return ACQ_DMA_STATUS_CONFIGURATION_FAILED;
    }

    /* Initialize buffer tracking */
    nextBufferIndex = ACQ_DMA_BUFFER_PING;
    frameSequence = 0u;
    notificationDropCount = 0u;

    dmaInitialized = pdTRUE;

    /*
     * Install the custom ISR.
     * Interrupt priority is configured in SpectrumAnalyzer.cydwr.
     */
    ISR_DMA_Done_StartEx(ACQ_DMA_CompletionISR);

    ISR_DMA_Done_ClearPending();

    return ACQ_DMA_STATUS_OK;
}


/*-----------------------------------------------------------
 * Start acquisition
 *----------------------------------------------------------*/

void ACQ_DMA_Start(void)
{
    if ((dmaInitialized != pdTRUE) ||
        (acquisitionRunning == pdTRUE))
    {
        return;
    }

    /* Discard any stale frame notifications */
    (void)xQueueReset(frameQueue);

    /* Restart at Ping / TD0 */
    nextBufferIndex = ACQ_DMA_BUFFER_PING;
    
    taskENTER_CRITICAL();

    bufferPending[ACQ_DMA_BUFFER_PING] = 0u;
    bufferPending[ACQ_DMA_BUFFER_PONG] = 0u;

    bufferGeneration[ACQ_DMA_BUFFER_PING]++;
    bufferGeneration[ACQ_DMA_BUFFER_PONG]++;

    taskEXIT_CRITICAL();

    ISR_DMA_Done_ClearPending();
    (void)CyDmaClearPendingDrq(DMA_ADC_Chan);

    (void)CyDmaChSetInitialTd(
        DMA_ADC_Chan,
        DMA_ADC_TD[0]
    );

    /* Power up ADC first */
    ADC_SAR_1_Start();

    /* Enable DMA before the first ADC conversion */
    {
        cystatus enableStatus = CyDmaChEnable(DMA_ADC_Chan, 1u);
        configASSERT(enableStatus == CYRET_SUCCESS);
        if (enableStatus != CYRET_SUCCESS) return;
    }

    /* Sampling starts last, explicitly set the boot divider. */
    Clock_Sample_SetDividerValue((uint16_t)(APP_SAMPLE_CLOCK_HZ / activeSampleRateHz));
    Clock_Sample_Start();

    acquisitionRunning = pdTRUE;
}


/* Runtime reconfiguration never disables the DMA channel or resets a TD.
 * The current TD may already contain samples at the old rate. Discard its
 * next completion (conservatively even when it was empty at the pause).
 * The caller is the only DSP consumer and is between processing frames. */
ACQ_DMA_Status_t ACQ_DMA_ChangeRate(uint32_t sampleRateHz)
{
    uint16_t divider;
    uint16_t timeout;
    uint8_t state = CY_DMA_STATUS_TD_ACTIVE;
    if (acquisitionRunning != pdTRUE)
        return ACQ_DMA_STATUS_CONFIGURATION_FAILED;
    if (!ACQ_DMA_CalculateDivider(sampleRateHz, &divider))
        return ACQ_DMA_STATUS_INVALID_SAMPLE_RATE;
    if (sampleRateHz == activeSampleRateHz)
        return ACQ_DMA_STATUS_OK;

    /* MASTER_CLK must remain running (generated StopBlock contract). */
    Clock_Sample_StopBlock();
    CyDelayUs(5u); /* baseline SAR conversion drain allowance */
    for (timeout = 0u; timeout < 1000u; ++timeout)
    {
        if (CyDmaChStatus(DMA_ADC_Chan, NULL, &state) != CYRET_SUCCESS)
        {
            state = CY_DMA_STATUS_TD_ACTIVE;
            break;
        }
        if ((state & CY_DMA_STATUS_TD_ACTIVE) == 0u)
            break;
        CyDelayUs(1u);
    }
    if ((state & CY_DMA_STATUS_TD_ACTIVE) != 0u || timeout == 1000u)
    {
        /* Restore old clock; even this pause may create a discontinuity. */
        taskENTER_CRITICAL();
        discardNextFrame = 2u; /* possible old completion plus partial TD */
        transitionDropCount += uxQueueMessagesWaiting(frameQueue);
        (void)xQueueReset(frameQueue);
        bufferPending[0] = bufferPending[1] = 0u;
        ++bufferGeneration[0]; ++bufferGeneration[1];
        taskEXIT_CRITICAL();
        Clock_Sample_Start();
        return ACQ_DMA_STATUS_DMA_TIMEOUT;
    }
    /* Clock stopped and final burst drained. Do NOT clear a pending DMA
     * completion IRQ, change nextBufferIndex, or touch TD configuration. */
    taskENTER_CRITICAL();
    transitionDropCount += uxQueueMessagesWaiting(frameQueue);
    (void)xQueueReset(frameQueue);
    bufferPending[0] = bufferPending[1] = 0u;
    ++bufferGeneration[0]; ++bufferGeneration[1];
    /* If a completion was latched just before masking IRQs, it may consume
     * the first discard even though the partial TD still contains old data. */
    discardNextFrame = ((*ISR_DMA_Done_INTC_SET_PD & ISR_DMA_Done__INTC_MASK) != 0u) ? 2u : 1u;
    taskEXIT_CRITICAL();
    Clock_Sample_SetDividerValue(divider);
    activeSampleRateHz = sampleRateHz;
    Clock_Sample_Start();
    return ACQ_DMA_STATUS_OK;
}

uint32_t ACQ_DMA_GetTransitionDropCount(void)
{
    return transitionDropCount;
}

/*-----------------------------------------------------------
 * Return frame queue
 *----------------------------------------------------------*/

QueueHandle_t ACQ_DMA_GetFrameQueue(void)
{
    return frameQueue;
}


/*-----------------------------------------------------------
 * Copy a completed buffer into private DSP memory
 *----------------------------------------------------------*/

BaseType_t ACQ_DMA_CopyBuffer(
    const ACQ_DMA_FrameEvent_t *event,
    uint16_t destination[APP_ADC_BLOCK_SAMPLES])
{
    const volatile uint16_t *source;

    uint32_t expectedGeneration;

    uint8_t index;

    uint16_t i;

    BaseType_t valid = pdFALSE;

    if ((event == NULL) || (destination == NULL))
    {
        return pdFAIL;
    }

    index = event->bufferIndex;

    if (index > ACQ_DMA_BUFFER_PONG)
    {
        return pdFAIL;
    }

    expectedGeneration = event->generation;

    /*
     * Check whether the event still references
     * the most recent completed generation.
     */
    taskENTER_CRITICAL();

    if ((bufferPending[index] != 0u) &&
        (bufferGeneration[index] == expectedGeneration) &&
        ((*ISR_DMA_Done_INTC_SET_PD & ISR_DMA_Done__INTC_MASK) == 0u))
    {
        valid = pdTRUE;
    }

    taskEXIT_CRITICAL();

    if (valid != pdTRUE)
    {
        return pdFAIL;
    }

    /* Select source buffer */
    if (index == ACQ_DMA_BUFFER_PING)
    {
        source = adcPingBuffer;
    }
    else
    {
        source = adcPongBuffer;
    }

    /*
     * Copy completed DMA data to private DSP memory.
     */
    for (i = 0u; i < APP_ADC_BLOCK_SAMPLES; i++)
    {
        destination[i] = source[i];
    }

    __DMB();
    /*
     * Verify generation again.
     *
     * If DMA reused this buffer during copying,
     * discard the potentially inconsistent copy.
     */
    taskENTER_CRITICAL();

    if ((bufferPending[index] != 0u) &&
        (bufferGeneration[index] == expectedGeneration) &&
        ((*ISR_DMA_Done_INTC_SET_PD & ISR_DMA_Done__INTC_MASK) == 0u))
    {
        bufferPending[index] = 0u;
        valid = pdTRUE;
    }
    else
    {
        valid = pdFALSE;
    }

    taskEXIT_CRITICAL();

    return (valid == pdTRUE) ? pdPASS : pdFAIL;
}


/*-----------------------------------------------------------
 * Notification-drop diagnostic
 *----------------------------------------------------------*/

uint32_t ACQ_DMA_GetNotificationDropCount(void)
{
    return notificationDropCount;
}

uint32_t ACQ_DMA_GetSampleRate(void)
{
    return activeSampleRateHz;
}

uint32_t ACQ_DMA_GetBufferOverrunCount(void)
{
    uint32_t count;

    taskENTER_CRITICAL();

    count = bufferOverrunCount;

    taskEXIT_CRITICAL();

    return count;
}


/* [] END OF FILE */
