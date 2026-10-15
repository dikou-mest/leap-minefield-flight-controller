/*
 * mw_TFLuna.c
 *
 *  Created on: 2026年3月28日
 *      Author: Jiang
 */

#include "mw_TFLuna.h"

uint8 USART3_RX_BUF[USART_REC_LEN];     //接收缓冲,最大USART_REC_LEN个字节.
//接收状态
//bit15，    接收完成标志
//bit14，    接收到0x0d
//bit13~0，  接收到的有效字节数目
uint16 USART3_RX_STA=0;       //接收状态标记

void Luna_Init(void)
{
    uart_init(UART3_TOF_NUM, UART3_TOF_BAUD, UART3_TX_PIN, UART3_RX_PIN);
    uart_rx_interrupt(UART3_TOF_NUM, 1); // 使能接收中断
}

//放中断获取数据拆包
void Luna_Data(uint8 Res)
{
    uint8_t checksum;

    if(USART3_RX_STA == 1 && USART3_RX_BUF[0] != 0x59)
    {
        USART3_RX_STA = 0;
    }else if(USART3_RX_STA == 2 && USART3_RX_BUF[1] != 0x59)
    {
        USART3_RX_STA = 0;
    }else if(USART3_RX_STA  == 9)
    {
        USART3_RX_STA = 0;
        checksum = USART3_RX_BUF[0] + USART3_RX_BUF[1] + USART3_RX_BUF[2] + USART3_RX_BUF[3] + USART3_RX_BUF[4]
        + USART3_RX_BUF[5] + USART3_RX_BUF[6] + USART3_RX_BUF[7];
        if(USART3_RX_BUF[8] == checksum){
            Lidar.Dist = USART3_RX_BUF[2]|(USART3_RX_BUF[3]<<8);
            Lidar.AMP  = USART3_RX_BUF[4]|(USART3_RX_BUF[5]<<8);
            Lidar.RecieveFlag = 1;
        }
    }else {
        USART3_RX_BUF[USART3_RX_STA]=Res ;
        USART3_RX_STA++;
    }
}

//原始数据
void Luna_GetData(lidar *lidar)
{

    if(lidar->RecieveFlag == 1)
    {

        lidar->RecieveFlag = 0;
    }

    USART3_RX_STA=0;
}


#define FILTER_WINDOW_SIZE 5  // 均值滤波窗口大小

//滑动均值滤波
void Luna_GetData_MAF(lidar *lidar)
{
    // 静态变量，用于记录历史数据和状态
    static uint16_t dist_buffer[FILTER_WINDOW_SIZE] = {0};  // 历史数据缓冲区
    static uint8_t buffer_index = 0;                        // 缓冲区索引
    static uint8_t buffer_fill_count = 0;                    // 缓冲区有效数据个数
    static uint16_t last_valid_dist = 0;                     // 上一次有效距离
    static uint8_t has_valid_data = 0;                      // 是否有过有效数据

    if(lidar->RecieveFlag == 1)
    {
        lidar->RecieveFlag = 0;

        uint16_t current_dist = lidar->Dist;  // 读取原始距离（不修改它）

        // 情况1: 当前数据为0
        if (current_dist == 0)
        {
            if (has_valid_data)
            {
                // 有历史有效数据，使用最后一次有效值
                lidar->filter_Dist = last_valid_dist;  // 保存到滤波结果字段
            }
            else
            {
                // 否则滤波结果保持为0
                lidar->filter_Dist = 0;
            }
        }
        // 情况2: 当前数据有效
        else
        {
            // 更新历史缓冲区
            dist_buffer[buffer_index] = current_dist;
            buffer_index = (buffer_index + 1) % FILTER_WINDOW_SIZE;

            // 更新缓冲区填充计数
            if (buffer_fill_count < FILTER_WINDOW_SIZE)
            {
                buffer_fill_count++;
            }

            // 计算均值
            uint32_t sum = 0;
            uint8_t valid_count = 0;

            for (uint8_t i = 0; i < buffer_fill_count; i++)
            {
                // 只对非零值求平均
                if (dist_buffer[i] != 0)
                {
                    sum += dist_buffer[i];
                    valid_count++;
                }
            }

            if (valid_count > 0)
            {
                // 计算平均值
                uint16_t avg_dist = (uint16_t)(sum / valid_count);

                // 更新最后有效值
                last_valid_dist = avg_dist;
                has_valid_data = 1;

                // 输出滤波后的值
                lidar->filter_Dist = avg_dist;
            }
            else
            {
                // 如果所有历史数据都是0，使用当前值
                last_valid_dist = current_dist;
                has_valid_data = 1;
                lidar->filter_Dist = current_dist;
            }
        }
    }

    USART3_RX_STA = 0;
}

// 一阶低通滤波实现
#define ALPHA 0.3f  // 滤波系数，0.2-0.5之间

void Luna_GetData_LPF(lidar *lidar)
{
    static float filtered_dist = 0.0f;  // 滤波后的浮点值
    static uint8_t is_first_sample = 1; // 首次采样标志
    static uint16_t last_valid = 0;     // 上一次有效值

    if(lidar->RecieveFlag == 1)
    {
        lidar->RecieveFlag = 0;

        uint16_t raw_dist = lidar->Dist;

        // 处理0值
        if (raw_dist == 0)
        {
            if (last_valid > 0)
            {
                lidar->filter_Dist = last_valid;  // 使用上一次有效值
            }
            else
            {
                lidar->filter_Dist = 0;  // 保持0
            }
        }
        else
        {
            // 更新上一次有效值
            last_valid = raw_dist;

            // 低通滤波
            if (is_first_sample)
            {
                filtered_dist = (float)raw_dist;
                is_first_sample = 0;
            }
            else
            {
                filtered_dist = ALPHA * (float)raw_dist + (1.0f - ALPHA) * filtered_dist;
            }

            // 保存滤波结果
            lidar->filter_Dist = (uint16_t)(filtered_dist + 0.5f);  // 四舍五入
        }
    }

    USART3_RX_STA = 0;
}




