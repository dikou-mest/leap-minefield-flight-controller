/*
 * mw_LC307.h
 *
 *  Created on: 2026Äê3ÔÂ26ÈÕ
 *      Author: Jiang
 */

#ifndef CODE_MW_LC307_H_
#define CODE_MW_LC307_H_

#include "zf_common_headfile.h"

#define UART1_PRINTF_BAUD   19200
#define UART1_DEBUG_NUM     UART_3
#define UART1_TX_PIN_NUM    UART3_TX_P15_6
#define UART1_RX_PIN_NUM    UART3_RX_P15_7

#define BF3901_60hz     (40)

//UART or IIC
#define CFG_FLOW_UART

typedef enum
{
    ok,
    ack_err,
    xor_err,
    timeout,
}CfgErrorCode;


struct flow_integral_frame {
    unsigned short frame_count_since_last_readout;
    signed short pixel_flow_x_integral;
    signed short pixel_flow_y_integral;
    signed short gyro_x_rate_integral;
    signed short gyro_y_rate_integral;
    signed short gyro_z_rate_integral;
    unsigned int integration_timespan;
    unsigned int sonar_timestamp;
    unsigned short ground_distance;
    signed short gyro_temperature;
    unsigned char qual;
} ;

struct flow_float{
    float x;
    float y;
    unsigned int dt;
    unsigned char qual;
    unsigned char  update;
};


extern float exp_rol_flow,exp_pit_flow;
extern float speed_y,speed_x;
extern float raw_speed_y, raw_speed_x;

int SensorConfig_Init(int cfg);
void Flow_Init(void);
void Flow_Duty(Flow_t *flow, float dT);
void Flow_Get(uint8 com_data);


#endif /* CODE_MW_LC307_H_ */

