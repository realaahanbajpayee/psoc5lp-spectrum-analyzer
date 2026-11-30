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


#ifndef PC_COMM_H
#define PC_COMM_H

#include <stdint.h>

#include "FreeRTOS.h"
#include "queue.h"

#include "app_config.h"

/* ============================================================
 * COMMAND IDENTIFIERS
 * ============================================================ */

#define PC_COMM_CMD_SET_CONFIG       0x01u

/* ============================================================
 * COMMAND STRUCTURE
 *
 * Received from the Python dashboard after CRC validation.
 * ============================================================ */

typedef struct
{
    uint32_t samplingRateHz;
    uint32_t cutoffHz;

    uint8_t lpfEnabled;
    uint8_t transactionId;

    /*
     * Coefficient order:
     * b0, b1, b2, a1, a2
     *
     * Signed Q2.30 representation.
     */
    int32_t lpfCoefficients[5];

} PC_Comm_Command_t;


/* ============================================================
 * COMMUNICATION DIAGNOSTICS
 * ============================================================ */

typedef struct
{
    uint32_t txFramesQueued;
    uint32_t txFramesSent;
    uint32_t txFramesDropped;
    uint32_t txBytesAccepted;

    uint32_t rxBytesReceived;
    uint32_t rxCommandsAccepted;
    uint32_t rxCommandDrops;
    uint32_t rxCrcErrors;
    uint32_t rxFormatErrors;

    uint8_t usbConfigured;

} PC_Comm_Diagnostics_t;


/* ============================================================
 * STATUS
 * ============================================================ */

typedef enum
{
    PC_COMM_STATUS_OK = 0,
    PC_COMM_STATUS_QUEUE_FAILED,
    PC_COMM_STATUS_NOT_INITIALIZED,
    PC_COMM_STATUS_INVALID_ARGUMENT

} PC_Comm_Status_t;


/* ============================================================
 * INITIALIZATION
 * ============================================================ */

/* Create application queues and initialize protocol state */
PC_Comm_Status_t PC_Comm_Init(void);

/* USB service task entry point */
void PC_Comm_Task(void *pvParameters);


/* ============================================================
 * TELEMETRY TRANSMISSION
 * ============================================================ */

/*
 * Queue one completed spectrum for transmission.
 *
 * bins_mV_q4 contains 65 unsigned Q12.4 magnitudes.
 *
 * Returns pdPASS if queued, otherwise errQUEUE_FULL.
 */
BaseType_t PC_Comm_QueueSpectrum(
    uint32_t samplingRateHz,
    uint32_t updateRateHz,
    uint32_t dspTimeUs,
    uint8_t lpfActive,
    uint8_t frameSequence,
    const uint16_t bins_mV_q4[APP_SPECTRUM_BINS]
);


/* ============================================================
 * CONFIGURATION RECEPTION
 * ============================================================ */

/* Queue containing validated host commands */
QueueHandle_t PC_Comm_GetCommandQueue(void);
#define PC_ACK_ACCEPTED 1u
#define PC_ACK_APPLIED  2u
#define PC_ACK_REJECTED 3u
#define PC_ACK_FAILED   4u
#define PC_ACK_BUSY     5u
void PC_Comm_QueueAck(const PC_Comm_Command_t *command, uint8_t status,
                      uint8_t detail, uint32_t activeFs, uint8_t activeLpf);


/* ============================================================
 * DIAGNOSTICS
 * ============================================================ */

void PC_Comm_GetDiagnostics(
    PC_Comm_Diagnostics_t *diagnostics
);

void PC_Comm_ResetDiagnostics(void);

#endif /* PC_COMM_H */


/* [] END OF FILE */
