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
#include <string.h>
#include <limits.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "app_config.h"
#include "pc_comm.h"
#include "perf_monitor.h"
#include "acq_dma.h"
#include "dsp_engine.h"


/* ============================================================
 * PROTOCOL LAYOUT
 * ============================================================ */

#define PC_TELEMETRY_OFFSET_SYNC          0u
#define PC_TELEMETRY_OFFSET_FS            2u
#define PC_TELEMETRY_OFFSET_UPDATE_RATE   6u
#define PC_TELEMETRY_OFFSET_DSP_TIME      8u
#define PC_TELEMETRY_OFFSET_LPF_STATUS    10u
#define PC_TELEMETRY_OFFSET_SEQUENCE      11u
#define PC_TELEMETRY_OFFSET_BINS          12u
#define PC_TELEMETRY_OFFSET_CRC           142u

#define PC_COMMAND_OFFSET_VERSION         2u
#define PC_COMMAND_OFFSET_ID              3u
#define PC_COMMAND_OFFSET_LENGTH          4u
#define PC_COMMAND_OFFSET_RESERVED        5u
#define PC_COMMAND_OFFSET_PAYLOAD         6u
#define PC_COMMAND_OFFSET_CRC             36u

#define PC_COMMAND_PAYLOAD_LENGTH         30u

#define PC_USB_RX_BUFFER_SIZE             64u

/* Coalesce complete protocol records into a bounded USB segment. */
#ifndef PC_TX_BATCH_RECORDS
#define PC_TX_BATCH_RECORDS               4u
#endif
#if (PC_TX_BATCH_RECORDS < 1u) || (PC_TX_BATCH_RECORDS > 4u)
#error PC_TX_BATCH_RECORDS must be 1 through 4
#endif
#define PC_TX_QUEUE_LENGTH                4u
#define PC_COMMAND_QUEUE_LENGTH           2u

#define PC_USB_START_DEVICE_NUMBER        0u


/* ============================================================
 * PRIVATE QUEUES AND STATE
 * ============================================================ */

static QueueHandle_t txQueue = NULL;
static QueueHandle_t commandQueue = NULL;
static QueueHandle_t ackQueue = NULL;
static uint8_t txIsAck = 0u; /* 1 = non-spectrum report */
static TickType_t nextDiagnosticTick;
volatile uint32_t pcUsbReconnectDrops = 0u;
extern volatile uint32_t appDspFramesCompleted, appDspCopyFailures, appDspCopyCycles, appDspStackMinWords;
static TaskHandle_t volatile usbTaskHandle = NULL;
static uint32_t txStartCycle;
/* EP2 is the bulk IN endpoint in this project's generated descriptor.
 * ISR publishes a timestamp and epoch; USB task owns all other counters.
 * All cycle totals are modulo 2^32. Compare consecutive diagnostic reports. */
static volatile uint32_t usbInEpoch, usbInDoneCycle;
static uint32_t usbFullPackets, usbShortPackets, usbZlpPackets;
static uint32_t usbMatches, usbUnmatched, usbArmIrqSum, usbIrqServiceSum;
static uint32_t usbRearmCount, usbIrqRearmSum;
static uint32_t txArmCycle, txArmEpoch, txLastDoneCycle;
static uint8_t txArmPending, txHaveCompletion;
volatile uint32_t pcUsbTxCyclesLast = 0u;
volatile uint32_t pcUsbTxCyclesMax = 0u;
volatile uint32_t pcConfigTelemetryDrops = 0u;
static void PC_Comm_WakeUsb(void)
{
    TaskHandle_t handle = usbTaskHandle;
    if (handle != NULL) (void)xTaskNotifyGive(handle);
}
static void PC_Comm_WakeUsbFromISR(void)
{
    BaseType_t higher = pdFALSE;
    TaskHandle_t handle = usbTaskHandle;
    if (handle != NULL)
    {
        vTaskNotifyGiveFromISR(handle, &higher);
        portYIELD_FROM_ISR(higher);
    }
}
void USBUART_1_EP_1_ISR_ExitCallback(void) { PC_Comm_WakeUsbFromISR(); }
void USBUART_1_EP_2_ISR_ExitCallback(void)
{
    usbInDoneCycle = PERF_GetCycleCount();
    ++usbInEpoch;
    PC_Comm_WakeUsbFromISR();
}
void USBUART_1_EP_3_ISR_ExitCallback(void) { PC_Comm_WakeUsbFromISR(); }
void USBUART_1_BUS_RESET_ISR_ExitCallback(void) { PC_Comm_WakeUsbFromISR(); }
volatile uint32_t pcAckDrops = 0u;
volatile uint32_t pcUsbStackMinWords = 0u;

static PC_Comm_Diagnostics_t commDiagnostics;


static uint8_t usbConfigured = 0u;

/* Command stream parser */
static uint8_t commandParser[APP_COMMAND_PACKET_BYTES];
static uint16_t commandParserIndex = 0u;

/* USB transmission state */
static uint8_t txBuffer[APP_TELEMETRY_PACKET_BYTES * PC_TX_BATCH_RECORDS];
static uint16_t txOffset = 0u;
static uint16_t txLength = 0u;
static uint8_t txConfirmedRecords = 0u;
static uint8_t txZlpSent = 0u;

static uint8_t txActive = 0u;



/* ============================================================
 * LITTLE-ENDIAN ENCODING
 * ============================================================ */

static void writeLE16(uint8_t *buffer, uint16_t value)
{
    buffer[0] = (uint8_t)(value & 0xFFu);
    buffer[1] = (uint8_t)((value >> 8u) & 0xFFu);
}


static void writeLE32(uint8_t *buffer, uint32_t value)
{
    buffer[0] = (uint8_t)(value & 0xFFu);
    buffer[1] = (uint8_t)((value >> 8u) & 0xFFu);
    buffer[2] = (uint8_t)((value >> 16u) & 0xFFu);
    buffer[3] = (uint8_t)((value >> 24u) & 0xFFu);
}


static uint16_t readLE16(const uint8_t *buffer)
{
    return (uint16_t)(
        (uint16_t)buffer[0]
        | ((uint16_t)buffer[1] << 8u)
    );
}


static uint32_t readLE32(const uint8_t *buffer)
{
    return
        ((uint32_t)buffer[0])
        | ((uint32_t)buffer[1] << 8u)
        | ((uint32_t)buffer[2] << 16u)
        | ((uint32_t)buffer[3] << 24u);
}


static int32_t readLE32Signed(const uint8_t *buffer)
{
    uint32_t raw = readLE32(buffer);
    int32_t result;

    memcpy(&result, &raw, sizeof(result));

    return result;
}


/* ============================================================
 * CRC-16/CCITT-FALSE
 *
 * Polynomial: 0x1021
 * Initial:    0xFFFF
 * Final XOR:  0x0000
 *
 * No reflection.
 * ============================================================ */

static uint16_t PC_Comm_CalculateCRC(
    const uint8_t *data,
    uint16_t length)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i;

    for (i = 0u; i < length; i++)
    {
        uint8_t bit;

        crc ^= (uint16_t)((uint16_t)data[i] << 8u);

        for (bit = 0u; bit < 8u; bit++)
        {
            if ((crc & 0x8000u) != 0u)
            {
                crc = (uint16_t)((crc << 1u) ^ 0x1021u);
            }
            else
            {
                crc = (uint16_t)(crc << 1u);
            }
        }
    }

    return crc;
}


/* ============================================================
 * SAMPLING-RATE VALIDATION
 * ============================================================ */

static uint8_t PC_Comm_IsValidSamplingRate(uint32_t fs)
{
    return
        (fs == APP_SAMPLE_RATE_10K_HZ) ||
        (fs == APP_SAMPLE_RATE_25K_HZ) ||
        (fs == APP_SAMPLE_RATE_50K_HZ) ||
        (fs == APP_SAMPLE_RATE_100K_HZ);
}


/* ============================================================
 * BIQUAD STABILITY VALIDATION
 *
 * Denominator:
 *
 * 1 + a1*z^-1 + a2*z^-2
 *
 * Strict second-order Jury conditions.
 * ============================================================ */

static uint8_t PC_Comm_IsStableBiquad(
    const int32_t coefficients[5])
{
    const int64_t one = (1LL << 30u);

    int64_t a1;
    int64_t a2;

    int64_t condition1;
    int64_t condition2;
    int64_t condition3;

    a1 = coefficients[3];
    a2 = coefficients[4];

    condition1 = one + a1 + a2;
    condition2 = one - a1 + a2;
    condition3 = one - a2;

    return
        (condition1 > 0) &&
        (condition2 > 0) &&
        (condition3 > 0);
}


/* ============================================================
 * TELEMETRY FRAME CONSTRUCTION
 *
 * Logical frame size: 144 bytes.
 *
 * Magnitudes use unsigned Q12.4 millivolts.
 * ============================================================ */

static void PC_Comm_BuildTelemetryPacket(
    uint8_t *packet,
    uint32_t fs,
    uint32_t updateRate,
    uint32_t dspTimeUs,
    uint8_t lpfActive,
    uint8_t sequence,
    const uint16_t bins[APP_SPECTRUM_BINS])
{
    uint16_t i;
    uint16_t crc;

    memset(packet, 0, APP_TELEMETRY_PACKET_BYTES);

    packet[0] = APP_TELEMETRY_SYNC_0;
    packet[1] = APP_TELEMETRY_SYNC_1;

    writeLE32(&packet[PC_TELEMETRY_OFFSET_FS], fs);

    /* Update rate is a uint16 field */
    if (updateRate > UINT16_MAX)
    {
        updateRate = UINT16_MAX;
    }

    writeLE16(
        &packet[PC_TELEMETRY_OFFSET_UPDATE_RATE],
        (uint16_t)updateRate
    );

    /* DSP execution time is a uint16 field */
    if (dspTimeUs > UINT16_MAX)
    {
        dspTimeUs = UINT16_MAX;
    }

    writeLE16(
        &packet[PC_TELEMETRY_OFFSET_DSP_TIME],
        (uint16_t)dspTimeUs
    );

    packet[PC_TELEMETRY_OFFSET_LPF_STATUS] =
        (lpfActive != 0u) ? 1u : 0u;

    packet[PC_TELEMETRY_OFFSET_SEQUENCE] = sequence;

    /* 65 magnitudes, two bytes each */
    for (i = 0u; i < APP_SPECTRUM_BINS; i++)
    {
        writeLE16(
            &packet[
                PC_TELEMETRY_OFFSET_BINS
                + (i * 2u)
            ],
            bins[i]
        );
    }

    /* CRC covers bytes 0 through 141 */
    crc = PC_Comm_CalculateCRC(
        packet,
        PC_TELEMETRY_OFFSET_CRC
    );

    writeLE16(
        &packet[PC_TELEMETRY_OFFSET_CRC],
        crc
    );
}


/* ============================================================
 * COMMAND VALIDATION AND DECODING
 *
 * Command frame: 38 bytes.
 *
 * Payload:
 *   fs_hz           uint32
 *   fc_hz           uint32
 *   lpf_enable      uint8
 *   reserved        uint8
 *   b0..a2           int32[5]
 * ============================================================ */

static uint8_t PC_Comm_DecodeCommand(
    const uint8_t *packet,
    PC_Comm_Command_t *command)
{
    uint16_t receivedCRC;
    uint16_t calculatedCRC;

    uint32_t fs;
    uint32_t fc;

    uint8_t i;

    if ((packet == NULL) || (command == NULL))
    {
        return 0u;
    }

    /* Synchronization */
    if ((packet[0] != APP_COMMAND_SYNC_0) ||
        (packet[1] != APP_COMMAND_SYNC_1))
    {
        return 0u;
    }

    /* Protocol metadata */
    if (packet[PC_COMMAND_OFFSET_VERSION] !=
        APP_PROTOCOL_VERSION)
    {
        return 0u;
    }

    if (packet[PC_COMMAND_OFFSET_ID] !=
        PC_COMM_CMD_SET_CONFIG)
    {
        return 0u;
    }

    if (packet[PC_COMMAND_OFFSET_LENGTH] !=
        PC_COMMAND_PAYLOAD_LENGTH)
    {
        return 0u;
    }

    /* Header byte 5 carries an opaque host transaction ID. */

    /* CRC verification */
    receivedCRC = readLE16(
        &packet[PC_COMMAND_OFFSET_CRC]
    );

    calculatedCRC = PC_Comm_CalculateCRC(
        packet,
        PC_COMMAND_OFFSET_CRC
    );

    if (receivedCRC != calculatedCRC)
    {
        taskENTER_CRITICAL();
        commDiagnostics.rxCrcErrors++;
        taskEXIT_CRITICAL();

        return 0u;
    }

    fs = readLE32(
        &packet[PC_COMMAND_OFFSET_PAYLOAD]
    );

    fc = readLE32(
        &packet[PC_COMMAND_OFFSET_PAYLOAD + 4u]
    );

    /* Sampling frequency */
    if (PC_Comm_IsValidSamplingRate(fs) == 0u)
    {
        return 0u;
    }

    /* LPF enable */
    if (packet[PC_COMMAND_OFFSET_PAYLOAD + 8u] > 1u)
    {
        return 0u;
    }

    /* Payload byte 9 is reserved; no external analog filter */
    if (packet[PC_COMMAND_OFFSET_PAYLOAD + 9u] != 0u)
    {
        return 0u;
    }

    /* Digital LPF cutoff range */
    if ((fc < APP_LPF_MIN_CUTOFF_HZ) ||
        ((uint64_t)fc * APP_LPF_MAX_CUTOFF_FS_DEN >
         (uint64_t)fs * APP_LPF_MAX_CUTOFF_FS_NUM))
    {
        return 0u;
    }

    command->transactionId = packet[PC_COMMAND_OFFSET_RESERVED];
    command->samplingRateHz = fs;
    command->cutoffHz = fc;

    command->lpfEnabled =
        packet[PC_COMMAND_OFFSET_PAYLOAD + 8u];

    /* Five signed Q2.30 coefficients */
    for (i = 0u; i < 5u; i++)
    {
        command->lpfCoefficients[i] =
            readLE32Signed(
                &packet[
                    PC_COMMAND_OFFSET_PAYLOAD
                    + 10u
                    + ((uint16_t)i * 4u)
                ]
            );
    }

    if (PC_Comm_IsStableBiquad(command->lpfCoefficients) == 0u)
        return 0u;

    return 1u;
}


/* ============================================================
 * COMMAND STREAM PARSER
 *
 * USB OUT packets are at most 64 bytes.
 * This parser reconstructs 38-byte application commands
 * across packet boundaries.
 * ============================================================ */

static void PC_Comm_ParseCommandByte(uint8_t receivedByte)
{
    PC_Comm_Command_t command;

    uint16_t i;

    if (commandParserIndex == 0u)
    {
        if (receivedByte == APP_COMMAND_SYNC_0)
        {
            commandParser[0] = receivedByte;
            commandParserIndex = 1u;
        }

        return;
    }

    if (commandParserIndex == 1u)
    {
        if (receivedByte == APP_COMMAND_SYNC_1)
        {
            commandParser[1] = receivedByte;
            commandParserIndex = 2u;
        }
        else if (receivedByte == APP_COMMAND_SYNC_0)
        {
            commandParser[0] = receivedByte;
        }
        else
        {
            commandParserIndex = 0u;
        }

        return;
    }

    commandParser[commandParserIndex] = receivedByte;
    commandParserIndex++;

    if (commandParserIndex >= APP_COMMAND_PACKET_BYTES)
    {
        if (PC_Comm_DecodeCommand(
                commandParser,
                &command) != 0u)
        {
            if (xQueueSend(
                    commandQueue,
                    &command,
                    0u) == pdPASS)
            {
                commDiagnostics.rxCommandsAccepted++;
                PC_Comm_QueueAck(&command, PC_ACK_ACCEPTED, 0u, 0u, 0u);
            }
            else
            {
                commDiagnostics.rxCommandDrops++;
                PC_Comm_QueueAck(&command, PC_ACK_BUSY, 0u, 0u, 0u);
            }

            commandParserIndex = 0u;
            return;
        }

        /*
         * The candidate frame was invalid.
         *
         * Search its suffix for the next synchronization pair
         * so that a damaged command does not permanently
         * desynchronize the byte stream parser.
         */
        commDiagnostics.rxFormatErrors++;
        /* Only trust transaction ID when CRC is valid. */
        if (readLE16(&commandParser[36]) == PC_Comm_CalculateCRC(commandParser, 36u))
        {
            memset(&command, 0, sizeof(command));
            command.transactionId = commandParser[5];
            PC_Comm_QueueAck(&command, PC_ACK_REJECTED, 2u, 0u, 0u);
        }
        commandParserIndex = 0u;

        for (i = 1u;
             i < (APP_COMMAND_PACKET_BYTES - 1u);
             i++)
        {
            if ((commandParser[i] == APP_COMMAND_SYNC_0) &&
                (commandParser[i + 1u] == APP_COMMAND_SYNC_1))
            {
                uint16_t remaining =
                    APP_COMMAND_PACKET_BYTES - i;

                memmove(
                    commandParser,
                    &commandParser[i],
                    remaining
                );

                commandParserIndex = remaining;
                break;
            }
        }
        if (commandParserIndex == 0u && commandParser[APP_COMMAND_PACKET_BYTES - 1u] == APP_COMMAND_SYNC_0)
        {
            commandParser[0] = APP_COMMAND_SYNC_0;
            commandParserIndex = 1u;
        }
    }
}


/* ============================================================
 * USB RECEIVE SERVICE
 * ============================================================ */

static BaseType_t PC_Comm_ServiceRx(void)
{
    uint8_t rxBuffer[PC_USB_RX_BUFFER_SIZE];

    uint16_t count;
    uint16_t received;
    uint16_t i;

    if (USBUART_1_DataIsReady() == 0u)
    {
        return pdFALSE;
    }

    count = USBUART_1_GetCount();

    if (count > PC_USB_RX_BUFFER_SIZE)
    {
        commDiagnostics.rxFormatErrors++;
        count = PC_USB_RX_BUFFER_SIZE;
    }

    /*
     * Read the entire received USB OUT packet.
     *
     * The USBUART component requires the complete received
     * packet to be consumed to re-enable the endpoint.
     */
    received = USBUART_1_GetData(rxBuffer, count);

    commDiagnostics.rxBytesReceived += received;

    for (i = 0u; i < received; i++)
    {
        PC_Comm_ParseCommandByte(rxBuffer[i]);
    }

    /*
     * Calling GetData with zero length also services a
     * received zero-length USB packet.
     */
    return pdTRUE;
}


/* ============================================================
 * USB TRANSMISSION SERVICE
 *
 * Sends at most one data chunk per invocation.
 * No indefinite busy-waiting.
 * ============================================================ */

/* Distinct AA 57 fixed 144-byte diagnostic packet. Counters are uint32 LE.
 * Snapshot fields are sampled sequentially and may straddle one frame. */
static void PC_Comm_BuildDiagnostic(uint8_t *packet)
{
    uint32_t values[22];
    PERF_Metrics_t perf;
    uint8_t i;
    PERF_GetMetrics(&perf);
    values[0] = ACQ_DMA_GetNotificationDropCount();
    values[1] = ACQ_DMA_GetBufferOverrunCount();
    values[2] = ACQ_DMA_GetTransitionDropCount();
    values[3] = appDspCopyFailures;
    values[4] = appDspFramesCompleted;
    values[5] = commDiagnostics.txFramesDropped;
    values[6] = commDiagnostics.txFramesSent;
    values[7] = pcConfigTelemetryDrops;
    values[8] = pcUsbReconnectDrops;
    values[9] = pcAckDrops;
    values[10] = appDspCopyCycles;
    values[11] = dspLpfCycles;
    values[12] = dspDcCycles;
    values[13] = dspWindowCycles;
    values[14] = dspFftCycles;
    values[15] = dspMagnitudeCycles;
    values[16] = pcUsbTxCyclesLast;
    values[17] = pcUsbTxCyclesMax;
    values[18] = appDspStackMinWords;
    values[19] = pcUsbStackMinWords;
    values[20] = perf.dspTimeUsMax;
    values[21] = perf.dwtAvailable ? perf.cpuClockHz : 0u;
    memset(packet, 0, APP_TELEMETRY_PACKET_BYTES);
    packet[0] = 0xAAu; packet[1] = 0x57u; packet[2] = 1u;
    for (i = 0u; i < 22u; ++i)
        writeLE32(&packet[4u + 4u*i], values[i]);
    /* Reserved diagnostic bytes: original 22 fields and version unchanged. */
    writeLE32(&packet[92], 0x31425055u); /* bytes UPB1 */
    writeLE32(&packet[96], usbInEpoch);
    writeLE32(&packet[100], usbFullPackets);
    writeLE32(&packet[104], usbShortPackets);
    writeLE32(&packet[108], usbZlpPackets);
    writeLE32(&packet[112], usbMatches);
    writeLE32(&packet[116], usbUnmatched);
    writeLE32(&packet[120], usbArmIrqSum);
    writeLE32(&packet[124], usbIrqServiceSum);
    writeLE32(&packet[128], usbRearmCount);
    writeLE32(&packet[132], usbIrqRearmSum);
    writeLE32(&packet[136], PERF_GetCycleCount());
    writeLE16(&packet[142], PC_Comm_CalculateCRC(packet, 142u));
}

/* Only called by USB task after CDCIsReady. Instrumentation does not
 * change packet lengths, queue policy or scheduling. */
static void PC_Comm_ArmPacket(const uint8_t *data, uint16_t length)
{
    uint32_t now;
    if (length == 0u) ++usbZlpPackets;
    else if (length == APP_USB_FS_MAX_PACKET_BYTES) ++usbFullPackets;
    else ++usbShortPackets;
    txArmEpoch = usbInEpoch;
    now = PERF_GetCycleCount();
    if (txHaveCompletion)
    {
        ++usbRearmCount;
        usbIrqRearmSum += now - txLastDoneCycle;
    }
    txHaveCompletion = 0u;
    txArmCycle = now;
    txArmPending = 1u;
    USBUART_1_PutData(data, length);
}

static void PC_Comm_ObserveCompletion(void)
{
    uint32_t epoch, done, now;
    if (!txArmPending) return;
    txArmPending = 0u;
    /* Ready has already been observed. EP2 ISR normally published both
     * fields before the USB task could execute. Snapshot as a pair. */
    taskENTER_CRITICAL();
    epoch = usbInEpoch;
    done = usbInDoneCycle;
    now = PERF_GetCycleCount();
    taskEXIT_CRITICAL();
    if ((uint32_t)(epoch - txArmEpoch) != 1u)
    {
        ++usbUnmatched;
        txHaveCompletion = 0u;
        return;
    }
    ++usbMatches;
    usbArmIrqSum += done - txArmCycle;
    usbIrqServiceSum += now - done;
    txLastDoneCycle = done;
    txHaveCompletion = 1u;
}

/* USB task is the sole consumer. Start a segment only when the IN
 * endpoint is ready. ACKs and diagnostics are sent individually. A bounded
 * spectrum batch is immutable until consumed, so an applied ACK can never
 * split a protocol record or overtake an already-started old-config batch.
 * No delay is added to collect a batch; only already-queued records join it.
 */
static BaseType_t PC_Comm_ServiceTx(void)
{
    uint16_t remaining, chunkSize;

    if (USBUART_1_CDCIsReady() == 0u)
        return pdFALSE;
    PC_Comm_ObserveCompletion();

    if (txActive == 0u)
    {
        TickType_t now = xTaskGetTickCount();
        txIsAck = (xQueueReceive(ackQueue, txBuffer, 0u) == pdPASS);
        if (!txIsAck && (int32_t)(now - nextDiagnosticTick) >= 0)
        {
            PC_Comm_BuildDiagnostic(txBuffer);
            txIsAck = 1u;
            nextDiagnosticTick = now + pdMS_TO_TICKS(1000u);
        }
        if (!txIsAck && xQueueReceive(txQueue, txBuffer, 0u) != pdPASS)
            return pdFALSE;

        txLength = APP_TELEMETRY_PACKET_BYTES;
        if (!txIsAck)
        {
            while (txLength < sizeof(txBuffer) &&
                   uxQueueMessagesWaiting(ackQueue) == 0u)
            {
                if (xQueueReceive(txQueue, &txBuffer[txLength], 0u) != pdPASS)
                    break;
                txLength += APP_TELEMETRY_PACKET_BYTES;
            }
        }
        txOffset = 0u;
        txConfirmedRecords = 0u;
        txZlpSent = 0u;
        txStartCycle = PERF_GetCycleCount();
        txActive = 1u;
    }

    /* Ready means the previously armed USB packet has completed. Count each
     * complete logical spectrum exactly once, even in a partially sent batch. */
    if (!txIsAck)
    {
        uint8_t confirmed = (uint8_t)(txOffset / APP_TELEMETRY_PACKET_BYTES);
        if (confirmed > txConfirmedRecords)
        {
            commDiagnostics.txFramesSent += confirmed - txConfirmedRecords;
            txConfirmedRecords = confirmed;
        }
    }

    if (txOffset == txLength)
    {
        /* A full-size final packet needs a ZLP to terminate this segment.
         * 4 x 144 = 576 is divisible by 64; 1, 2, 3 records end short. */
        if ((txLength % APP_USB_FS_MAX_PACKET_BYTES) == 0u && !txZlpSent)
        {
            PC_Comm_ArmPacket(txBuffer, 0u);
            txZlpSent = 1u;
            return pdTRUE;
        }
        if (!txIsAck)
        {
            /* Preserve single-record metric semantics in batch mode as an
             * amortized segment duration, not individual spectrum latency. */
            uint32_t elapsed = PERF_GetCycleCount() - txStartCycle;
            elapsed /= (uint32_t)(txLength / APP_TELEMETRY_PACKET_BYTES);
            pcUsbTxCyclesLast = elapsed;
            if (elapsed > pcUsbTxCyclesMax) pcUsbTxCyclesMax = elapsed;
        }
        txHaveCompletion = 0u; /* exclude inter-segment idle */
        txActive = 0u;
        txOffset = 0u;
        txLength = 0u;
        txConfirmedRecords = 0u;
        return pdTRUE;
    }
    remaining = txLength - txOffset;
    chunkSize = remaining;
    if (chunkSize > APP_USB_FS_MAX_PACKET_BYTES)
        chunkSize = APP_USB_FS_MAX_PACKET_BYTES;

    PC_Comm_ArmPacket(&txBuffer[txOffset], chunkSize);
    txOffset += chunkSize;
    commDiagnostics.txBytesAccepted += chunkSize;
    return pdTRUE;
}


/* ============================================================
 * INITIALIZATION
 * ============================================================ */

PC_Comm_Status_t PC_Comm_Init(void)
{
    txQueue = xQueueCreate(
        PC_TX_QUEUE_LENGTH,
        APP_TELEMETRY_PACKET_BYTES
    );

    if (txQueue == NULL)
    {
        return PC_COMM_STATUS_QUEUE_FAILED;
    }

    commandQueue = xQueueCreate(
        PC_COMMAND_QUEUE_LENGTH,
        sizeof(PC_Comm_Command_t)
    );

    if (commandQueue == NULL)
    {
        vQueueDelete(txQueue);
        txQueue = NULL;

        return PC_COMM_STATUS_QUEUE_FAILED;
    }

    ackQueue = xQueueCreate(4u, APP_TELEMETRY_PACKET_BYTES);
    if (ackQueue == NULL) return PC_COMM_STATUS_QUEUE_FAILED;

    memset(
        &commDiagnostics,
        0,
        sizeof(commDiagnostics)
    );

    memset(commandParser, 0, sizeof(commandParser));

    commandParserIndex = 0u;


    usbConfigured = 0u;

    txOffset = 0u;
    txLength = 0u;
    txConfirmedRecords = 0u;
    txZlpSent = 0u;
    txActive = 0u;
    txArmPending = 0u;
    txHaveCompletion = 0u;

    return PC_COMM_STATUS_OK;
}


/* ACK has distinct sync AA 56, fixed 144 bytes, CRC at 142.
 * Acceptance and application are different events. */
void PC_Comm_QueueAck(const PC_Comm_Command_t *command, uint8_t status,
                      uint8_t detail, uint32_t activeFs, uint8_t activeLpf)
{
    uint8_t packet[APP_TELEMETRY_PACKET_BYTES] = {0};
    packet[0] = 0xAAu; packet[1] = 0x56u;
    packet[2] = command->transactionId; packet[3] = status;
    packet[4] = detail; packet[5] = activeLpf;
    writeLE32(&packet[6], activeFs);
    writeLE32(&packet[10], command->samplingRateHz);
    writeLE32(&packet[14], command->cutoffHz);
    writeLE16(&packet[142], PC_Comm_CalculateCRC(packet, 142u));
    if (status == PC_ACK_APPLIED)
    {
        /* Already-started USB frame finishes before ACK; queued old frames
         * must not appear after it. DSP is the sole spectrum producer. */
        taskENTER_CRITICAL();
        pcConfigTelemetryDrops += uxQueueMessagesWaiting(txQueue);
        (void)xQueueReset(txQueue);
        taskEXIT_CRITICAL();
    }
    if (xQueueSend(ackQueue, packet, 0u) != pdPASS)
    {
        taskENTER_CRITICAL(); ++pcAckDrops; taskEXIT_CRITICAL();
    }
    PC_Comm_WakeUsb();
}

/* ============================================================
 * QUEUE COMPLETED SPECTRUM
 * ============================================================ */

BaseType_t PC_Comm_QueueSpectrum(
    uint32_t samplingRateHz,
    uint32_t updateRateHz,
    uint32_t dspTimeUs,
    uint8_t lpfActive,
    uint8_t frameSequence,
    const uint16_t bins_mV_q4[APP_SPECTRUM_BINS])
{
    uint8_t packet[APP_TELEMETRY_PACKET_BYTES];

    if ((txQueue == NULL) || (bins_mV_q4 == NULL))
    {
        return errQUEUE_FULL;
    }

    PC_Comm_BuildTelemetryPacket(
        packet,
        samplingRateHz,
        updateRateHz,
        dspTimeUs,
        lpfActive,
        frameSequence,
        bins_mV_q4
    );

    if (xQueueSend(txQueue, packet, 0u) == pdPASS)
    {
        taskENTER_CRITICAL();
        commDiagnostics.txFramesQueued++;
        taskEXIT_CRITICAL();
        PC_Comm_WakeUsb();

        return pdPASS;
    }

    taskENTER_CRITICAL();
    commDiagnostics.txFramesDropped++;
    taskEXIT_CRITICAL();

    return errQUEUE_FULL;
}


/* ============================================================
 * USB SERVICE TASK
 * ============================================================ */

void PC_Comm_Task(void *pvParameters)
{
    BaseType_t rxProgress;
    BaseType_t txProgress;
    uint8_t configurationChanged;
    uint32_t serviceCount = 0u;

    (void)pvParameters;

    /*
     * Start USBFS in 3.3 V operation mode.
     * The CY8CKIT-059 target operates at 3.3 V.
     */
    usbTaskHandle = xTaskGetCurrentTaskHandle();
    USBUART_1_Start(
        PC_USB_START_DEVICE_NUMBER,
        USBUART_1_3V_OPERATION
    );



    for (;;)
    {
        configurationChanged = USBUART_1_IsConfigurationChanged();
        if (configurationChanged || USBUART_1_GetConfiguration() == 0u)
        {
            if (usbConfigured != 0u)
            {
                usbConfigured = 0u;
                commDiagnostics.usbConfigured = 0u;

                pcUsbReconnectDrops += uxQueueMessagesWaiting(txQueue);
                if (txActive && !txIsAck)
                    pcUsbReconnectDrops += (txLength / APP_TELEMETRY_PACKET_BYTES) - txConfirmedRecords;
                txArmPending = 0u;
                txHaveCompletion = 0u;
                txActive = 0u;
                txOffset = 0u;
                txLength = 0u;
                txConfirmedRecords = 0u;
                txZlpSent = 0u;
        
                (void)xQueueReset(txQueue);
                (void)xQueueReset(ackQueue);
                (void)xQueueReset(commandQueue);

                commandParserIndex = 0u;
            }

            if (USBUART_1_GetConfiguration() == 0u)
            {
                vTaskDelay(pdMS_TO_TICKS(10u));
                continue;
            }
        }

        /*
         * Host has enumerated and assigned a configuration.
         * Initialize CDC reception once per configuration.
         */
        if (usbConfigured == 0u)
        {
            if (USBUART_1_CDC_Init() != USBUART_1_SUCCESS)
            {
                vTaskDelay(10u);
                continue;
            }

            nextDiagnosticTick = xTaskGetTickCount() + pdMS_TO_TICKS(1000u);
            usbConfigured = 1u;

            commDiagnostics.usbConfigured = 1u;
        }

        rxProgress = PC_Comm_ServiceRx();
        txProgress = PC_Comm_ServiceTx();

        if ((++serviceCount & 255u) == 0u)
            pcUsbStackMinWords = uxTaskGetStackHighWaterMark(NULL);
        /* No busy-yield: block if no progress. Higher USB priority keeps
         * OUT endpoint responsive even during DSP overload. */
        if (rxProgress == pdFALSE && txProgress == pdFALSE)
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2u));

    }

    /* Not reached */
}


/* ============================================================
 * COMMAND QUEUE ACCESS
 * ============================================================ */

QueueHandle_t PC_Comm_GetCommandQueue(void)
{
    return commandQueue;
}


/* ============================================================
 * DIAGNOSTICS
 * ============================================================ */

void PC_Comm_GetDiagnostics(
    PC_Comm_Diagnostics_t *diagnostics)
{
    if (diagnostics == NULL)
    {
        return;
    }

    taskENTER_CRITICAL();

    *diagnostics = commDiagnostics;

    taskEXIT_CRITICAL();
}


void PC_Comm_ResetDiagnostics(void)
{
    taskENTER_CRITICAL();

    memset(
        &commDiagnostics,
        0,
        sizeof(commDiagnostics)
    );

    commDiagnostics.usbConfigured = usbConfigured;

    taskEXIT_CRITICAL();
}


/* [] END OF FILE */
