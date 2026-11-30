/*
 * mw_LC307.c
 *
 *  Created on: 2026年3月26日
 *      Author: Jiang
 */

#include "mw_LC307.h"


#define  OPEN_CONFIG_MODE                0XAA
#define  CONFIG_SENSOR_PARAM             0XBB
#define  CLOSE_CONFIG_MODE               0XDD

//BF3901
#define BF3901_ADDR 0xdc

#define FLOW_INTERFACE_V1_30

static unsigned char flow_buffer[50];
static unsigned char uart_flag=0;

struct flow_integral_frame  flow_data_frame;
struct flow_float flow_raw;

float speed_y,speed_x = 0;


const static uint8_t tab_BF3901_60hz[] = {
0x12, 0x80, 0x11, 0x30, 0x1b, 0x06, 0x6b, 0x43, 0x12, 0x20, 0x3a, 0x00, 0x15, 0x02, 0x62, 0x81, 0x08, 0xa0, 0x06, 0x68, 0x2b, 0x20, 0x92, 0x25, 0x27, 0x97, 0x17, 0x01, 0x18, 0x79,
0x19, 0x00, 0x1a, 0xa0, 0x03, 0x00, 0x13, 0x00, 0x01, 0x13, 0x02, 0x20, 0x87, 0x16, 0x8c, 0x01, 0x8d, 0xcc, 0x13, 0x07, 0x33, 0x10, 0x34, 0x1d, 0x35, 0x46, 0x36, 0x40, 0x37, 0xa4,
0x38, 0x7c, 0x65, 0x46, 0x66, 0x46, 0x6e, 0x20, 0x9b, 0xa4, 0x9c, 0x7c, 0xbc, 0x0c, 0xbd, 0xa4, 0xbe, 0x7c, 0x20, 0x09, 0x09, 0x03, 0x72, 0x2f, 0x73, 0x2f, 0x74, 0xa7, 0x75, 0x12,
0x79, 0x8d, 0x7a, 0x00, 0x7e, 0xfa, 0x70, 0x0f, 0x7c, 0x84, 0x7d, 0xba, 0x5b, 0xc2, 0x76, 0x90, 0x7b, 0x55, 0x71, 0x46, 0x77, 0xdd, 0x13, 0x0f, 0x8a, 0x10, 0x8b, 0x20, 0x8e, 0x21,
0x8f, 0x40, 0x94, 0x41, 0x95, 0x7e, 0x96, 0x7f, 0x97, 0xf3, 0x13, 0x07, 0x24, 0x58, 0x97, 0x48, 0x25, 0x08, 0x94, 0xb5, 0x95, 0xc0, 0x80, 0xf4, 0x81, 0xe0, 0x82, 0x1b, 0x83, 0x37,
0x84, 0x39, 0x85, 0x58, 0x86, 0xff, 0x89, 0x15, 0x8a, 0xb8, 0x8b, 0x99, 0x39, 0x98, 0x3f, 0x98, 0x90, 0xa0, 0x91, 0xe0, 0x40, 0x20, 0x41, 0x28, 0x42, 0x26, 0x43, 0x25, 0x44, 0x1f,
0x45, 0x1a, 0x46, 0x16, 0x47, 0x12, 0x48, 0x0f, 0x49, 0x0d, 0x4b, 0x0b, 0x4c, 0x0a, 0x4e, 0x08, 0x4f, 0x06, 0x50, 0x06, 0x5a, 0x56, 0x51, 0x1b, 0x52, 0x04, 0x53, 0x4a, 0x54, 0x26,
0x57, 0x75, 0x58, 0x2b, 0x5a, 0xd6, 0x51, 0x28, 0x52, 0x1e, 0x53, 0x9e, 0x54, 0x70, 0x57, 0x50, 0x58, 0x07, 0x5c, 0x28, 0xb0, 0xe0, 0xb1, 0xc0, 0xb2, 0xb0, 0xb3, 0x4f, 0xb4, 0x63,
0xb4, 0xe3, 0xb1, 0xf0, 0xb2, 0xa0, 0x55, 0x00, 0x56, 0x40, 0x96, 0x50, 0x9a, 0x30, 0x6a, 0x81, 0x23, 0x33, 0xa0, 0xd0, 0xa1, 0x31, 0xa6, 0x04, 0xa2, 0x0f, 0xa3, 0x2b, 0xa4, 0x0f,
0xa5, 0x2b, 0xa7, 0x9a, 0xa8, 0x1c, 0xa9, 0x11, 0xaa, 0x16, 0xab, 0x16, 0xac, 0x3c, 0xad, 0xf0, 0xae, 0x57, 0xc6, 0xaa, 0xd2, 0x78, 0xd0, 0xb4, 0xd1, 0x00, 0xc8, 0x10, 0xc9, 0x12,
0xd3, 0x09, 0xd4, 0x2a, 0xee, 0x4c, 0x7e, 0xfa, 0x74, 0xa7, 0x78, 0x4e, 0x60, 0xe7, 0x61, 0xc8, 0x6d, 0x70, 0x1e, 0x39, 0x98, 0x1a, 0x9d, 0xf0
};

static void SensorConfig_UartSend(uint8_t dat)
{
    uart_write_byte(UART1_DEBUG_NUM, dat);
}

void Flow_Init(void)
{
    int Cfg = 9;

    gpio_set_level(P21_4, 0);
    system_delay_ms(300);

    do
    {
        Cfg = SensorConfig_Init(BF3901_60hz);
#if !PROTOCOL_UART0_BINARY_EN
        printf("%d\n", Cfg);
#endif
    } while(Cfg != 0);

//    gpio_set_level(P21_4, 1);

//    if(Cfg == 0)
//    {
//        gpio_set_level(P21_4, 0);
//    }

//    pmw3901_init();
}

/***********************    ***************************/
int SensorConfig_Init(int cfg)
{
            uint16_t i, len;
            uint8_t tab_focus[5], tab[1024];
            uint8_t recv[3];
            uint8_t sensor_addr;
            int recv_cnt;
            int cfg_select = cfg;

//            fifo_init(&uart1_data_fifo, FIFO_DATA_8BIT, uart1_data_buffer, 64);
            uart_init(UART1_DEBUG_NUM, UART1_PRINTF_BAUD, UART1_TX_PIN_NUM, UART1_RX_PIN_NUM);

            system_delay_ms(100);

//data prepare

            switch(cfg_select)
            {
                case BF3901_60hz:
                            tab_focus[0] = 0x96;
                            tab_focus[1] = 0x26;

                            sensor_addr = BF3901_ADDR;
                            len = sizeof(tab_BF3901_60hz);
                            for(i=0;i<len;i++)
                                tab[i] = tab_BF3901_60hz[i];
                        break;
                default:
                            break;
}
            tab_focus[2] = 0xbc;
            tab_focus[3] = 0x50;
            tab_focus[4] = tab_focus[0]^tab_focus[1]^tab_focus[2]^tab_focus[3];

#ifdef CFG_FLOW_UART
//send 0xAA
                SensorConfig_UartSend(0xAA);
//send 0xAB
                SensorConfig_UartSend(0xAB);
                SensorConfig_UartSend(tab_focus[0]);
                SensorConfig_UartSend(tab_focus[1]);
                SensorConfig_UartSend(tab_focus[2]);
                SensorConfig_UartSend(tab_focus[3]);
                SensorConfig_UartSend(tab_focus[4]);
            //recv ack
            recv_cnt = 0;
            recv[recv_cnt++] = uart_read_byte(UART1_DEBUG_NUM);
            while(recv_cnt<3)
            {
                recv[recv_cnt++] = uart_read_byte(UART1_DEBUG_NUM);
            }

            if(((recv[0]^recv[1]) != recv[2]))
                    return xor_err; //У
            if(recv[1] != 0x00)
                    return ack_err; //оƬ    ֵ
//send 0xBB
            for(i=0; i<len;i+=2 )
             {
                    SensorConfig_UartSend(0xBB);
                    SensorConfig_UartSend(sensor_addr);
                    SensorConfig_UartSend(tab[i]);
                    SensorConfig_UartSend(tab[i+1]);
                    SensorConfig_UartSend(sensor_addr^tab[i]^tab[i+1]);
//recv ack
                    recv_cnt = 0;
                    while(recv_cnt<3)
                    {
                        recv[recv_cnt++] = uart_read_byte(UART1_DEBUG_NUM);
                    }

                    if(((recv[0]^recv[1]) != recv[2]))
                            return xor_err;   //оƬ    ֵУ
                    if(recv[1] != 0x00)
                            return ack_err; //оƬ    ֵ
             }
//send 0xDD
            SensorConfig_UartSend(0xDD);

            uart_rx_interrupt(UART1_DEBUG_NUM, 1); // 使能接收中断

            return ok;
#else
            return ok;
#endif

}

void Flow_Get(uint8 com_data)
{
    static unsigned char indata,flow_status,i;

    indata = com_data;

#ifdef FLOW_INTERFACE_V1_30
        switch(flow_status)
        {
            case 2:
                        if(indata == 0x0A)
                            flow_status = 3;
                        else
                            flow_status = 0;
                break;
            case 3:
                    flow_buffer[i++] = indata;

                if(12 == i) //28个字节收满,新版本光流12个字节1113
                {
                    i=0;
                    flow_status = 0;
                    uart_flag = 1;
}
                break;

            default:
                        if(indata == 0xFE)
                            flow_status = 2;
                        else
                            flow_status = 0;

                            uart_flag = 0;
                break;
        }
#else
    switch(flow_status)
        {
            case 2:
                        if(indata == 0x1c)
                            flow_status = 3;
                        else
                            flow_status = 0;
                break;
            case 3:
                    flow_buffer[i++] = indata;

                if(28 == i) //28个字节收满
                {
                    i=0;
                    flow_status = 0;
                    uart_flag = 1;
                }
                break;

            default:
                        if(indata == 0xFE)
                            flow_status = 2;
                        else
                            flow_status = 0;

                            uart_flag = 0;
                break;
        }

#endif
}

void flow_Decode(const unsigned char* f_buf)
{
#ifdef FLOW_INTERFACE_V1_30
                flow_data_frame.pixel_flow_x_integral          = f_buf[0] + (f_buf[1]<<8);
                flow_data_frame.pixel_flow_y_integral          = f_buf[2] + (f_buf[3]<<8);
                flow_data_frame.integration_timespan           = f_buf[4]+ (f_buf[5]<<8) + (f_buf[14]<<16) + (f_buf[15]<<24);
                flow_data_frame.ground_distance                = f_buf[6] + (f_buf[7]<<8);
                flow_data_frame.qual                           = f_buf[8] ;
                                flow_data_frame.gyro_temperature               = f_buf[9] ; //实际为新版本中的valid
//                flow_data_frame.valid                                    = f_buf[9] ;
#else
                    flow_data_frame.frame_count_since_last_readout = f_buf[0] + (f_buf[1]<<8);
                flow_data_frame.pixel_flow_x_integral          = f_buf[2] + (f_buf[3]<<8);
                flow_data_frame.pixel_flow_y_integral          = f_buf[4] + (f_buf[5]<<8);
                flow_data_frame.gyro_x_rate_integral           = f_buf[6] + (f_buf[7]<<8);
                flow_data_frame.gyro_y_rate_integral           = f_buf[8] + (f_buf[9]<<8);
                flow_data_frame.gyro_z_rate_integral           = f_buf[10]+ (f_buf[11]<<8);
                flow_data_frame.integration_timespan           = f_buf[12]+ (f_buf[13]<<8) + (f_buf[14]<<16) + (f_buf[15]<<24);
                flow_data_frame.sonar_timestamp                = f_buf[16] + (f_buf[17]<<8) + (f_buf[18]<<16) + (f_buf[19]<<24);
                flow_data_frame.ground_distance                = f_buf[20] + (f_buf[21]<<8);
                flow_data_frame.gyro_temperature               = f_buf[22] + (f_buf[23]<<8);
                flow_data_frame.qual                           = f_buf[24] ;
#endif
    flow_raw.x = -1.0*flow_data_frame.pixel_flow_x_integral/10000.0f;
    flow_raw.y = -1.0*flow_data_frame.pixel_flow_y_integral/10000.0f;   //为了保留精度，在传输前*10000，所以使用时再/10000，负号是为了匹配传感器方向
    flow_raw.qual =   flow_data_frame.qual;
    flow_raw.dt     =       flow_data_frame.integration_timespan;
    flow_raw.update = 1;
}

#define FLOW_FILTER_ALPHA    0.3f  // 滤波系数，0.3
#define GYRO_LPF_ALPHA       1.0f
#define GYRO_COMP_LIMIT      5.0f  // 陀螺仪补偿限幅值，需根据光流最大输出范围测试得出

// 辅助限幅宏
#define LIMIT(x, min, max)  (((x) < (min)) ? (min) : (((x) > (max)) ? (max) : (x)))

float filtered_speed_x = 0.0f;
float filtered_speed_y = 0.0f;
float raw_speed_y, raw_speed_x = 0;

float gyro_lpf_x = 0.0f;
float gyro_lpf_y = 0.0f;

void Flow_Duty(Flow_t *flow, float dT)
{
    const float deg2rad = 0.0174533f;

//    gyro_lpf_x = GYRO_LPF_ALPHA * imu.gyro_x + (1.0f - GYRO_LPF_ALPHA) * gyro_lpf_x;
//    gyro_lpf_y = GYRO_LPF_ALPHA * imu.gyro_y + (1.0f - GYRO_LPF_ALPHA) * gyro_lpf_y;

    if(1 == uart_flag)      // 如果接收完成，则转换更新数据，否则使用旧的数据
    {
        uart_flag = 0;
        flow_Decode(&flow_buffer[0]);

        // 计算原始速度
        raw_speed_y = 130.0f * (flow_raw.y / dT);  // 速度 cm/s  Tof.filter_Dist /
        raw_speed_x = 130.0f * (flow_raw.x / dT);  // 速度 cm/s

        // 4. 旋转补偿 (带限幅)
        // 注意补偿方向的正负号，需拿在手里晃动飞机进行验证
        float comp_x = LIMIT(gyro_lpf_y, -GYRO_COMP_LIMIT, GYRO_COMP_LIMIT);
        float comp_y = LIMIT(gyro_lpf_x , -GYRO_COMP_LIMIT, GYRO_COMP_LIMIT);
//
        raw_speed_y = raw_speed_y + (comp_x);
        raw_speed_x = raw_speed_x + comp_y;

        // 应用一阶低通滤波
        filtered_speed_y = FLOW_FILTER_ALPHA * raw_speed_y + (1.0f - FLOW_FILTER_ALPHA) * filtered_speed_y;
        filtered_speed_x = FLOW_FILTER_ALPHA * raw_speed_x + (1.0f - FLOW_FILTER_ALPHA) * filtered_speed_x;

        flow->x_pos += (filtered_speed_x + flow->x_dot) * 0.5 * dT;
        flow->y_pos += (filtered_speed_y + flow->y_dot) * 0.5 * dT;

        flow->y_dot = filtered_speed_y;
        flow->x_dot = filtered_speed_x;

//        if(flow->x_dot < 1.4 && flow->x_dot > -1.4)
//        {
//            flow->x_dot = 0;
//        }
//        if(flow->y_dot < 1.4 && flow->y_dot > -1.4)
//        {
//            flow->y_dot = 0;
//        }
    }
}





