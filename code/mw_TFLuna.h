/*
 * mw_TFLuna.h
 *
 *  Created on: 2026年3月28日
 *      Author: Jiang
 */

#ifndef CODE_MW_TFLUNA_H_
#define CODE_MW_TFLUNA_H_

#include "zf_common_headfile.h"

#define USART_REC_LEN           200

#define UART3_TOF_BAUD      115200
#define UART3_TOF_NUM       UART_3
#define UART3_TX_PIN        UART3_TX_P15_6
#define UART3_RX_PIN        UART3_RX_P15_7

void Luna_Init(void);
void Luna_GetData_LPF(lidar *lidar);    // 一阶低通滤波
void Luna_GetData_MAF(lidar *lidar);    //滑动均值滤波
void Luna_GetData(lidar *lidar);        //原始数据
void Luna_Data(uint8 Res);              //中断获取原始数据拆包

extern uint16 USART3_RX_STA;



#endif /* CODE_MW_TFLUNA_H_ */
