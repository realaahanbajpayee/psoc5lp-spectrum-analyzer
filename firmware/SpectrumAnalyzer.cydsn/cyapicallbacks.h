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
#ifndef CYAPICALLBACKS_H
#define CYAPICALLBACKS_H
    

    /*Define your macro callbacks here */
    /*For more information, refer to the Writing Code topic in the PSoC Creator Help.*/

#define USBUART_1_EP_1_ISR_EXIT_CALLBACK
#define USBUART_1_EP_2_ISR_EXIT_CALLBACK
#define USBUART_1_EP_3_ISR_EXIT_CALLBACK
#define USBUART_1_BUS_RESET_ISR_EXIT_CALLBACK
void USBUART_1_EP_1_ISR_ExitCallback(void);
void USBUART_1_EP_2_ISR_ExitCallback(void);
void USBUART_1_EP_3_ISR_ExitCallback(void);
void USBUART_1_BUS_RESET_ISR_ExitCallback(void);
    
    
#endif /* CYAPICALLBACKS_H */   
/* [] */
