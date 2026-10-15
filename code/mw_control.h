#ifndef __MW_CONTROL_H__
#define __MW_CONTROL_H__

#include "zf_common_headfile.h"
#include "common_types.h"

// 电机速度结构体
typedef struct
{
    float motor1; // 电机1速度 (0-1000)
    float motor2; // 电机2速度 (0-1000)
    float motor3; // 电机3速度 (0-1000)
    float motor4; // 电机4速度 (0-1000)
} motor_speed_t;

// PID控制器结构体
typedef struct
{
    float Target;           // 当前目标值
    float Actual;           // 当前测量值

    float Last_Act;         // 上一时刻测量值
    float last_error;       // 上一时刻误差
    float last_last_error;  // 上上一时刻误差

    float kp;               // 比例系数
    float ki;               // 积分系数
    float kd;               // 微分系数

    float POut;             // 比例项输出
    float IOut;             // 积分项输出
    float DOut;             // 微分项输出

    float sep_threshold;    // 积分分离阈值
    float integral;         // 积分项累积

    float Out;
    float max_integral;     // 积分项最大累积
    float max_output;       // 最大输出

} pid_controller_t;

typedef struct
{
    // 定高环（并联）
    pid_controller_t pid_altitude;
    float altitude_base_throttle;

    // 光流速度环（串级外环）
    pid_controller_t pid_roll_flow;
    pid_controller_t pid_pitch_flow;


    // 角度环（串级中环）
    pid_controller_t pid_roll_angle;
    pid_controller_t pid_pitch_angle;
    pid_controller_t pid_yaw_angle;

    // 四元数环(类似角度环) - 外环
    pid_controller_t pid_q1;
    pid_controller_t pid_q2;
    pid_controller_t pid_q3;

    // 角速度环（串级内环）
    pid_controller_t pid_roll_rate;
    pid_controller_t pid_pitch_rate;
    pid_controller_t pid_yaw_rate;

    float roll_rate_cmd;
    float pitch_rate_cmd;
    float yaw_rate_cmd;

} control_system_t;

typedef struct
{
    uint16_t motor1_pwm; // 电机1 PWM 占空比
    uint16_t motor2_pwm; // 电机2 PWM 占空比
    uint16_t motor3_pwm; // 电机3 PWM 占空比
    uint16_t motor4_pwm; // 电机4 PWM 占空比
} motor_pwm_t;

// 姿态控制初始化
void control_init(void);

// 姿态控制计算
void control_attitude(RC_DataTypeDef *rc, attitude_t *target_attitude);

// 高度控制计算
float control_update_Height_loop(Tof_t *Tof, float dt);

// 角度控制外环
void control_update_angle_loop(const attitude_t *target, const attitude_t *current, attitude_t *rate_cmd_out, float dt);


void control_update_flow_loop(Flow_t *flow, attitude_t *Target, float dt);

// 高度控制环
float Heinght_pid_update(pid_controller_t *pid, float error, float dt);

// 基础四元数的外环控制
//void control_update_quaternion_loop(const quaternion_t *q_target, const quaternion_t *q_current, attitude_t *rate_cmd, float dt);

// 角速度控制内环
void control_update_rate_loop(const attitude_t *rate_cmd, const attitude_t *gyro_rate, float *r_out, float *p_out, float *y_out, float dt);

// 电机混控（四轴X构型）
void control_motor_mixer(float throttle, float roll_out, float pitch_out, float yaw_out, float height_out, motor_speed_t *motor_speed);

// 电机转PWM
void motor_to_pwm(motor_speed_t motor_speed, motor_pwm_t *motor_pwm);

void motor_control_stop(void);

void motor_control_pwm(motor_speed_t motor_speed);

// PID控制器函数
void pid_init(pid_controller_t *pid, float kp, float ki, float kd, float max_integral, float max_output, float sep_threshold);
float Angle_pid_update(pid_controller_t *pid, float error, float dt);
float Rate_pid_update(pid_controller_t *pid, float error, float dt);
float flow_pid_update(pid_controller_t *pid, float error, float dt);
float Height_pid_update(pid_controller_t *pid, float error, float dt);
void all_pid_reset(void);
int handle_tuning_command(char* cmd, control_system_t* control);

extern control_system_t g_control_sys;
extern motor_pwm_t motor_pwm;
extern motor_speed_t motor_speed;
extern int16_t altitude_Target;
extern float FF_pos_y, FF_pos_x;

#endif
