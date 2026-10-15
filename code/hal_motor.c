#include "hal_motor.h"

/**
 * @brief ���õ�������ٶ�(����ռ�ձ�)(ռ�ձȷ�Χ��1.12/20*duty_max ~ 2.0/20*duty_max)
 */
void motor_set_speed(pwm_channel_enum pwmch, int16_t PWM_IN)
{
    // 特殊处理：0表示完全停止
    if (PWM_IN == 0)
    {
        pwm_set_duty(pwmch, 0);
        return;
    }
    
    // ����PWM��Χ
    if (PWM_IN < MOTOR_PWM_MIN)
        PWM_IN = MOTOR_PWM_MIN;
    if (PWM_IN > MOTOR_PWM_MAX)
        PWM_IN = MOTOR_PWM_MAX;

    // ����PWMռ�ձ�
    pwm_set_duty(pwmch, PWM_IN);
}

/**
 * @brief ֹͣ���е��
 */
void motor_stop_all(void)
{
    motor_set_speed(PWMA, 0);
    motor_set_speed(PWMB, 0);
    motor_set_speed(PWMC, 0);
    motor_set_speed(PWMD, 0);
}

/**
 * @brief ������٣��������ת�٣�
 */
void motor_idle_all(void)
{
    motor_set_speed(PWMA, MOTOR_PWM_IDLE);
    motor_set_speed(PWMB, MOTOR_PWM_IDLE);
    motor_set_speed(PWMC, MOTOR_PWM_IDLE);
    motor_set_speed(PWMD, MOTOR_PWM_IDLE);
}
