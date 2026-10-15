/*
 * mw_uart.h
 *
 *  Created on: 2026Äê4ÔÂ9ÈÕ
 *      Author: Jiang
 */

#ifndef CODE_MW_UART_H_
#define CODE_MW_UART_H_

#include "zf_common_headfile.h"

uint8 Uart_init (void);
void uart_callback(void);
uint32 uart_data_get(char *fifo_get_data);
void Uart1_Printf(char *format, ...);

extern float target_x, target_y;
extern uint8 rx_interrupt_flag;

#endif /* CODE_MW_UART_H_ */
