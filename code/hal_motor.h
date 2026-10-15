#ifndef __HAL_MOTOR_H__
#define __HAL_MOTOR_H__

#include "zf_common_headfile.h"

// 电机PWM占空比范围定义(1ms-2ms)
#define MOTOR_PWM_MIN   (1.0 / 20 * PWM_DUTY_MAX)   // 最小占空比
#define MOTOR_PWM_MAX   (2.0 / 20 * PWM_DUTY_MAX)   // 最大占空比
#define MOTOR_PWM_IDLE  (1.20 / 20 * PWM_DUTY_MAX) // 空转占空比

// 电机控制函数
void motor_set_speed(pwm_channel_enum pwmch, int16_t PWM_IN); // 设置电机的PWM占空比
void motor_stop_all(void);                                    // 停止所有电机

void motor_idle_all(void); // 使电机空转

#endif
