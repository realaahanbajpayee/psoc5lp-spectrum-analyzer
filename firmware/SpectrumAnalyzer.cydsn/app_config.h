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


#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

/* FFT configuration */
#define APP_FFT_SIZE                    128u
#define APP_FFT_STAGES                  7u
#define APP_SPECTRUM_BINS               65u

/* ADC and DMA configuration */
#define APP_ADC_BLOCK_SAMPLES           128u
#define APP_ADC_SAMPLE_BYTES            2u
#define APP_ADC_BUFFER_BYTES            256u
#define APP_DMA_TD_COUNT                2u
#define APP_FRAME_QUEUE_LENGTH           2u

/* Supported sampling frequencies */
#define APP_SAMPLE_RATE_10K_HZ          10000u
#define APP_SAMPLE_RATE_25K_HZ          25000u
#define APP_SAMPLE_RATE_50K_HZ          50000u
#define APP_SAMPLE_RATE_100K_HZ         100000u

#define APP_DEFAULT_SAMPLE_RATE_HZ      APP_SAMPLE_RATE_100K_HZ

/* Digital LPF configuration */
#define APP_LPF_ORDER                   2u
#define APP_LPF_MIN_CUTOFF_HZ           100u
#define APP_LPF_MAX_CUTOFF_FS_NUM       45u
#define APP_LPF_MAX_CUTOFF_FS_DEN       100u

/* Fixed-point arithmetic */
#define APP_Q15_SCALE                   32768L
#define APP_Q30_SCALE                   1073741824L

/* Spectrum analysis */
#define APP_MAX_PEAKS                   3u

/* USB protocol */
#define APP_USB_FS_MAX_PACKET_BYTES     64u
#define APP_TELEMETRY_PACKET_BYTES      144u
#define APP_COMMAND_PACKET_BYTES        38u

#define APP_PROTOCOL_VERSION            1u

#define APP_TELEMETRY_SYNC_0            0xAAu
#define APP_TELEMETRY_SYNC_1            0x55u

#define APP_COMMAND_SYNC_0              0x55u
#define APP_COMMAND_SYNC_1              0xAAu

/* RTOS task priorities */
#define APP_DSP_TASK_PRIORITY           3u
#define APP_USB_TASK_PRIORITY           4u
#define APP_CONTROL_TASK_PRIORITY       2u
#define APP_STATUS_TASK_PRIORITY        1u
    
/* Application task stack sizes: words, not bytes */
#define APP_DSP_TASK_STACK_SIZE       640u
#define APP_USB_TASK_STACK_SIZE       512u
#define APP_CONTROL_TASK_STACK_SIZE   256u
#define APP_STATUS_TASK_STACK_SIZE    128u    
    
    
/* Clock_Sample source: MASTER_CLK */
#define APP_SAMPLE_CLOCK_HZ    76000000UL


#endif /* APP_CONFIG_H */




/* [] END OF FILE */
