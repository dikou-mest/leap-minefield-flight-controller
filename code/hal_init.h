#ifndef __HAL_INIT_H__
#define __HAL_INIT_H__

#include "zf_common_headfile.h"

// 硬件初始化函数
void hal_init(void);

// 各个外设初始化函数
void hal_uart_init(void);
void hal_spi_init(void);
void hal_can_init(void);
void hal_pwm_init(void);
void hal_adc_init(void);
void hal_gpio_init(void);

/*----------------------------------------------------------*/
// PWM配置(用于驱动电调)
// 电调周期20ms,脉宽1~2ms之间(即占空比在5%~10%)
// 低油门(1ms)--高油门(2ms)
// (上述基于临时测量,更严谨数据需要等飞控成品再检验)
#define PWM_FREQ 50

#define PWM_DUTY_INIT 0 // 占空比初始值给0,防止直接起飞

#define PWMA ATOM1_CH3_P15_0
#define PWMB ATOM1_CH1_P21_3
#define PWMC ATOM3_CH0_P00_9
#define PWMD ATOM1_CH6_P02_6
/*----------------------------------------------------------*/

#endif
