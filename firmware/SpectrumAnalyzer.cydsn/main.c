/*

 * ========================================
 *
 * Copyright IIITB, 2026
 * All Rights Reserved
 * UNPUBLISHED, LICENSED SOFTWARE.
 *
 * CONFIDENTIAL AND PROPRIETARY INFORMATION
 * WHICH IS THE PROPERTY OF IIITB.
 *
 * ========================================
*/
#include "project.h"

#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "app_config.h"
#include "acq_dma.h"
#include "dsp_engine.h"
#include "perf_monitor.h"
#include "pc_comm.h"

/* ============================================================
 * APPLICATION STATE
 * ============================================================ */

#define APP_INITIAL_SAMPLE_RATE_HZ  APP_DEFAULT_SAMPLE_RATE_HZ
#define APP_ADC_CODE_MASK            0x0FFFu
#define APP_ADC_MIDPOINT             2048

static uint32_t activeSampleRateHz =
    APP_INITIAL_SAMPLE_RATE_HZ;

static uint8_t appLpfEnabled = 0u;
/* Debugger-readable diagnostics; all application configuration owned by DSP. */
volatile uint32_t appDspFramesCompleted = 0u;
volatile uint32_t appDspCopyFailures = 0u;
volatile uint32_t appDspCopyCycles = 0u;
volatile uint32_t appDspStackMinWords = 0u;
volatile uint32_t appFatalReason = 0u;
volatile unsigned long appAssertLine = 0u;
const char * volatile appAssertFile = NULL;
static DSP_BiquadQ30_t appBiquad = {APP_Q30_SCALE, 0, 0, 0, 0};

static void APP_ApplyPendingConfig(void)
{
    PC_Comm_Command_t cmd;
    DSP_BiquadQ30_t coeff;
    ACQ_DMA_Status_t result;
    uint8_t rateChanged, filterChanged;
    if (xQueueReceive(PC_Comm_GetCommandQueue(), &cmd, 0u) != pdPASS)
        return;
    coeff.b0 = cmd.lpfCoefficients[0]; coeff.b1 = cmd.lpfCoefficients[1];
    coeff.b2 = cmd.lpfCoefficients[2]; coeff.a1 = cmd.lpfCoefficients[3];
    coeff.a2 = cmd.lpfCoefficients[4];
    rateChanged = (cmd.samplingRateHz != activeSampleRateHz);
    filterChanged = (coeff.b0 != appBiquad.b0 || coeff.b1 != appBiquad.b1 ||
        coeff.b2 != appBiquad.b2 || coeff.a1 != appBiquad.a1 || coeff.a2 != appBiquad.a2);
    /* Validate/install while no DSP frame is executing. Parser validates all coefficients. */
    if (DSP_SetLPFConfig(&coeff, cmd.lpfEnabled) != DSP_STATUS_OK)
    {
        PC_Comm_QueueAck(&cmd, PC_ACK_REJECTED, 1u, activeSampleRateHz, appLpfEnabled);
        return;
    }
    if (rateChanged)
    {
        result = ACQ_DMA_ChangeRate(cmd.samplingRateHz);
        if (result != ACQ_DMA_STATUS_OK)
        {
            (void)DSP_SetLPFConfig(&appBiquad, appLpfEnabled);
            DSP_ResetFilterState();
            PC_Comm_QueueAck(&cmd, PC_ACK_FAILED, (uint8_t)result, activeSampleRateHz, appLpfEnabled);
            return;
        }
        activeSampleRateHz = cmd.samplingRateHz;
        PERF_ResetMetrics();
    }
    if (rateChanged)
        DSP_ResetFilterState();
    else if (filterChanged)
        DSP_ResetBiquadState();
    appBiquad = coeff;
    appLpfEnabled = cmd.lpfEnabled;
    PC_Comm_QueueAck(&cmd, PC_ACK_APPLIED, 0u, activeSampleRateHz, appLpfEnabled);
}

/* ============================================================
 * CORE EXCEPTION VECTOR INSTALLATION
 *
 * Required for the FreeRTOS GCC ARM_CM3 port.
 * Based on the validated project setup SOP.
 * ============================================================ */

extern void vPortSVCHandler(void);
extern void xPortPendSVHandler(void);
extern void xPortSysTickHandler(void);

static void FreeRTOS_InstallCoreVectors(void)
{
    uint8 savedInterruptState;

    savedInterruptState = CyEnterCriticalSection();

    (void)CyIntSetSysVector(
        11u,
        (cyisraddress)vPortSVCHandler
    );

    (void)CyIntSetSysVector(
        14u,
        (cyisraddress)xPortPendSVHandler
    );

    (void)CyIntSetSysVector(
        15u,
        (cyisraddress)xPortSysTickHandler
    );

    CyExitCriticalSection(savedInterruptState);
}



/* ============================================================
 * APPLICATION ERROR HANDLER
 * ============================================================ */

static void APP_FatalError(void)
{
    appFatalReason = 1u;
    CyGlobalIntDisable;

    Pin_LED_Write(0u);
    Pin_Debug_Write(0u);

    for (;;)
    {
        /* Halt on unrecoverable initialization failure */
    }
}


/* ============================================================
 * ADC RAW DATA TO SIGNED Q15
 *
 * Initial assumption:
 *
 * - Single-ended 12-bit SAR output.
 * - Right-aligned unsigned ADC result.
 * - Input range 0 to 2.048 V.
 * - Midpoint = 1.024 V.
 *
 * Verify the actual SAR result representation in the lab.
 * ============================================================ */

static int16_t APP_AdcToQ15(uint16_t adcRaw)
{
    int32_t centered;
    int32_t converted;

    centered =
        (int32_t)(adcRaw & APP_ADC_CODE_MASK)
        - APP_ADC_MIDPOINT;

    converted = centered * 16;

    if (converted > INT16_MAX)
    {
        converted = INT16_MAX;
    }
    else if (converted < INT16_MIN)
    {
        converted = INT16_MIN;
    }

    return (int16_t)converted;
}


/* ============================================================
 * TASK 1: DSP PIPELINE
 *
 * Priority: 3
 *
 * DMA event -> buffer copy -> ADC conversion
 * -> DSP -> performance measurement -> telemetry queue
 * ============================================================ */

static void vDspPipelineTask(void *pvParameters)
{
    QueueHandle_t frameQueue;

    ACQ_DMA_FrameEvent_t frameEvent;

    uint16_t rawSamples[APP_ADC_BLOCK_SAMPLES];

    int16_t inputQ15[APP_FFT_SIZE];

    DSP_Spectrum_t spectrum;

    PERF_Metrics_t metrics;

    DSP_Status_t dspStatus;

    uint16_t i;
    uint32_t copyStart;

    (void)pvParameters;

    frameQueue = ACQ_DMA_GetFrameQueue();

    if (frameQueue == NULL)
    {
        APP_FatalError();
    }

    /*
     * Start the acquisition hardware only after the RTOS
     * scheduler and application tasks have been initialized.
     */
    ACQ_DMA_Start();

    for (;;)
    {
        /* Apply only between DSP frames; never from USB/control task. */
        APP_ApplyPendingConfig();
        /*
         * Wait until DMA completes Ping or Pong.
         */
        if (xQueueReceive(
                frameQueue,
                &frameEvent,
                pdMS_TO_TICKS(20u)) != pdPASS)
        {
            continue;
        }

        /*
         * Copy the completed DMA buffer into private memory.
         *
         * This must happen promptly because DMA will eventually
         * reuse the original Ping/Pong buffer.
         */
        copyStart = PERF_GetCycleCount();
        if (ACQ_DMA_CopyBuffer(
                &frameEvent,
                rawSamples) != pdPASS)
        {
            appDspCopyFailures++;
            continue;
        }
        appDspCopyCycles = PERF_GetCycleCount() - copyStart;

        /*
         * Convert 12-bit ADC results into signed Q15.
         */
        for (i = 0u; i < APP_FFT_SIZE; i++)
        {
            inputQ15[i] = APP_AdcToQ15(rawSamples[i]);
        }

        /*
         * DSP timing starts after acquisition-buffer copying.
         */
        PERF_DspBegin();

        dspStatus = DSP_ProcessFrame(
            inputQ15,
            &spectrum
        );

        PERF_DspEnd();

        if (dspStatus != DSP_STATUS_OK)
        {
            continue;
        }

        /*
         * Record one completed spectrum.
         * This also produces the debug GPIO pulse.
         */
        appDspFramesCompleted++;
        if ((appDspFramesCompleted & 255u) == 0u)
            appDspStackMinWords = uxTaskGetStackHighWaterMark(NULL);
        PERF_RecordSpectrum(activeSampleRateHz);

        PERF_GetMetrics(&metrics);

        /*
         * Queue the spectrum for independent USB transmission.
         *
         * A full USB queue does not block DSP processing.
         */
        (void)PC_Comm_QueueSpectrum(
            activeSampleRateHz,
            metrics.updateRateHz,
            metrics.dspTimeUsLast,
            appLpfEnabled,
            (uint8_t)frameEvent.sequence,
            spectrum.bins_mV_q4
        );
    }
}


/* ============================================================
 * TASK 3: USB COMMUNICATION
 *
 * Priority: 2
 * ============================================================ */

static void vUsbTask(void *pvParameters)
{
    PC_Comm_Task(pvParameters);
}


/* ============================================================
 * TASK 4: STATUS LED
 *
 * Priority: 1
 * ============================================================ */

static void vStatusLedTask(void *pvParameters)
{
    uint8_t ledState = 0u;

    (void)pvParameters;

    for (;;)
    {
        ledState ^= 1u;

        Pin_LED_Write(ledState);

        vTaskDelay(pdMS_TO_TICKS(500u));
    }
}



int main(void)
{
    BaseType_t taskStatus;

    DSP_Status_t dspStatus;

    ACQ_DMA_Status_t dmaStatus;

    PC_Comm_Status_t commStatus;

    PERF_Status_t perfStatus;

    /* Keep interrupts disabled during initialization */
    CyGlobalIntDisable;

    /* Install FreeRTOS Cortex-M3 core exception handlers */
    FreeRTOS_InstallCoreVectors();

    /* Establish safe GPIO startup states */
    Pin_Debug_Write(0u);
    Pin_LED_Write(0u);

    /* Initialize DSP */
    dspStatus = DSP_Init();

    if (dspStatus != DSP_STATUS_OK)
    {
        APP_FatalError();
    }

    /* Initial ADC calibration: provisional 1.024 V peak */
    if (DSP_SetCalibration(1024u) != DSP_STATUS_OK)
    {
        APP_FatalError();
    }

    /* Initialize DWT performance measurement */
    perfStatus = PERF_Init(
        (uint32_t)BCLK__BUS_CLK__HZ
    );

    /*
     * DWT unavailability is nonfatal.
     * GPIO update-rate measurement remains available.
     */
    if (perfStatus == PERF_STATUS_INVALID_CLOCK)
    {
        APP_FatalError();
    }

    /* Initialize Ping-Pong DMA and frame queue */
    dmaStatus = ACQ_DMA_Init();

    if (dmaStatus != ACQ_DMA_STATUS_OK)
    {
        APP_FatalError();
    }

    /* Create USB telemetry and command queues */
    commStatus = PC_Comm_Init();

    if (commStatus != PC_COMM_STATUS_OK)
    {
        APP_FatalError();
    }

    /* Create DSP pipeline task */
    taskStatus = xTaskCreate(
        vDspPipelineTask,
        "DSP",
        APP_DSP_TASK_STACK_SIZE,
        NULL,
        APP_DSP_TASK_PRIORITY,
        NULL
    );

    if (taskStatus != pdPASS)
    {
        APP_FatalError();
    }

    /* Create USB communication task */
    taskStatus = xTaskCreate(
        vUsbTask,
        "USB",
        APP_USB_TASK_STACK_SIZE,
        NULL,
        APP_USB_TASK_PRIORITY,
        NULL
    );

    if (taskStatus != pdPASS)
    {
        APP_FatalError();
    }

    /* Create system heartbeat task */
    taskStatus = xTaskCreate(
        vStatusLedTask,
        "Status",
        APP_STATUS_TASK_STACK_SIZE,
        NULL,
        APP_STATUS_TASK_PRIORITY,
        NULL
    );

    if (taskStatus != pdPASS)
    {
        APP_FatalError();
    }

    /*
     * FreeRTOS now owns the application scheduler and SysTick.
     *
     * Acquisition is started inside vDspPipelineTask.
     */
    vTaskStartScheduler();

    /* Scheduler should never return */
    APP_FatalError();
    
    for(;;)
    {
        /* Place your application code here. */
    }
}

/* ============================================================
 * STACK OVERFLOW HOOK
 * Required by FreeRTOSConfig.h
 * ============================================================ */

void vApplicationStackOverflowHook(
    TaskHandle_t xTask,
    char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;

    appFatalReason = 2u; /* stack overflow */
    taskDISABLE_INTERRUPTS();

    for (;;)
    {
        /* Halt on stack overflow */
    }
}

/* [] END OF FILE */
