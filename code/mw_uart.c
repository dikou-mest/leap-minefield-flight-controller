/*
 * mw_uart.c
 *
 *  Created on: 2026年4月9日
 *      Author: Jiang
 */

#include "mw_uart.h"

static  fifo_struct     uart_fifo;                                  // fifo缓冲区结构体定义
static  uint8           uart_buffer[64];                            // 数据存放数组

float target_x, target_y;

#define UART3_BAUD      115200
#define UART3_NUM       UART_1
#define UART3_TX_PIN    UART1_TX_P33_12
#define UART3_RX_PIN    UART1_RX_P33_13


uint8 Uart_init(void)
{
    uint8 return_state = 0;

    fifo_init(&uart_fifo, FIFO_DATA_8BIT, uart_buffer, 64);

    uart_init(UART3_NUM, UART3_BAUD, UART3_TX_PIN, UART3_RX_PIN);
    uart_rx_interrupt(UART3_NUM, 1);

    return return_state;
}

#define BLE_MAX_RX_LEN 10
uint8 rx_interrupt_flag;

void uart_callback(void)
{
    static uint32 ret = 0;
    static uint8 fifo_get_data[BLE_MAX_RX_LEN] = { 0 };
    static uint8 receive_flag = 0;
    static uint8 Pre_x_val, Pre_y_val = 0;
    static uint16 x_val_cnt, y_val_cnt;

    uint8 data = 0;

    // 1. 直接从硬件读取本次中断接收到的 1 个字节数据 (极其重要)
    // 假设逐飞科技/逐飞库的读数据接口长这样，把数据读到局部变量 data 中
    uart_query_byte(UART3_NUM, &data);

    // 2. 发现帧头，重置参数，开始新一帧数据的接收
    if (data == '@')
    {
        ret = 0;
        memset(fifo_get_data, 0, sizeof(fifo_get_data));
        receive_flag = 1;
    }

    // 3. 处于接收状态
    if (receive_flag)
    {
        if (ret < BLE_MAX_RX_LEN)
        {
            fifo_get_data[ret] = data;
            ret++;

            // 4. 检查是否接收到帧尾
            if (data == '!')
            {
                // 检查数据长度是否符合预期 (@XXXXYYYY! 共10字节)
                if (ret == 10 && fifo_get_data[0] == '@' && fifo_get_data[9] == '!')
                {
                    bool is_valid = true;
                    for (int j = 1; j <= 8; j++)
                    {
                        if (fifo_get_data[j] < '0' || fifo_get_data[j] > '9')
                        {
                            is_valid = false;
                            break;
                        }
                    }

                    // 如果校验通过，开始解析数据
                    if (is_valid)
                    {
                        float x_val = (float)((fifo_get_data[2] - '0') * 100 +
                                              (fifo_get_data[3] - '0') * 10  +
                                              (fifo_get_data[4] - '0'));


                        if(x_val == 999)
                        {
                            x_val = Pre_x_val;
                            x_val_cnt++;
                            if(x_val_cnt > 100)
                            {
                                x_val = 0;
                            }
                        }
                        else
                        {
                            x_val_cnt = 0;
                        }

                        if(fifo_get_data[1] != '9' || x_val == 0)
                            target_x = (fifo_get_data[1] == '1') ? -x_val : x_val;

                        Pre_x_val = target_x;

                        float y_val = (float)((fifo_get_data[6] - '0') * 100 +
                                              (fifo_get_data[7] - '0') * 10  +
                                              (fifo_get_data[8] - '0'));

                        if(y_val == 999)
                        {
                            y_val = Pre_y_val;
                            y_val_cnt++;
                            if(y_val_cnt > 100)
                            {
                                y_val = 0;
                            }
                        }
                        else
                        {
                            y_val_cnt = 0;
                        }

                        if(fifo_get_data[5] != '9' || y_val == 0 )
                            target_y = (fifo_get_data[5] == '1') ? -y_val : y_val;

                        Pre_y_val = target_y;
                    }
                }

                // 接收完一帧(不管对错)，复位状态机，等待下一个 '@'
                ret = 0;
                receive_flag = 0;
            }
        }
        else
        {
            // 缓冲区溢出保护
            ret = 0;
            receive_flag = 0;
        }
    }
}

//蓝牙接收数据，数组接收：uint8 fifo_get_data[64];
uint32 uart_data_get(char *fifo_get_data)
{
    uint32 fifo_data_count = 0;

    fifo_data_count = fifo_used(&uart_fifo);                    // 查看 fifo 是否有数据
    if(fifo_data_count != 0)                                    // 读取到数据了
    {
        fifo_read_buffer(&uart_fifo, fifo_get_data, &fifo_data_count, FIFO_READ_AND_CLEAN);
    }

    return fifo_data_count;
}

uint32 uart1_send_string (const char *str)
{
    zf_assert(NULL != str);
    uint16 time_count = 0;
    uint32 len = strlen(str);
    while(0 != len)
    {
        if(30 <= len)                                                           // 数据分 30byte 每包发送
        {
            uart_write_buffer(UART_1, (const uint8 *)str, 30);  // 发送数据
            str += 30;                                                          // 地址偏移
            len -= 30;                                                          // 数量
            time_count = 0;
        }
        else                                                                    // 不足 30byte 的数据一次性发送完毕
        {
            uart_write_buffer(UART_1, (const uint8 *)str, len); // 发送数据
            len = 0;
            break;
        }
    }
    return len;
}

//使用方法和printf类似
void Uart1_Printf(char *format, ...)
{
    char String[100];
    va_list arg;
    va_start(arg, format);
    vsprintf(String, format, arg);
    va_end(arg);
    uart1_send_string(String);
}












