/*
 * common_types.h
 *
 *  Created on: 2026年1月8日
 *      Author: Jiang
 */

// 其他.h文件想用"mw_attitude.h"的结构体，直接调用"mw_attitude.h"会报错
// 故该文件用于存放#include "mw_attitude.h"里面的结构体定义
// 需要时调用该头文件

#ifndef CODE_COMMON_TYPES_H_
#define CODE_COMMON_TYPES_H_

// 传感器IMU数据结构体
typedef struct
{
    float gyro_x;  // 陀螺仪X轴 (deg/s)
    float gyro_y;  // 陀螺仪Y轴 (deg/s)
    float gyro_z;  // 陀螺仪Z轴 (deg/s)
    float accel_x; // 加速度计X轴 (m/s^2)
    float accel_y; // 加速度计Y轴 (m/s^2)
    float accel_z; // 加速度计Z轴 (m/s^2)
} sensor_imu_t;

// 姿态角结构体（欧拉角）
typedef struct
{
    float roll;  // 滚转角 (deg绕x轴)
    float pitch; // 俯仰角 (deg)
    float yaw;   // 偏航角 (deg)
} attitude_t;

// 四元数结构体
typedef struct
{
    float q0, q1, q2, q3; // 实部 ,i ,j ,k
} quaternion_t;

typedef struct
{
    uint8_t L_Y_Value;
    uint8_t L_X_Value;
    uint8_t R_Y_Value;
    uint8_t R_X_Value;

    uint8_t botton_1;
    uint8_t botton_2;
    uint8_t botton_3;
    uint8_t botton_4;
} RC_DataTypeDef;

// 系统运行状态定义
typedef enum
{
    SYS_STATE_INIT = 0, // 初始化
    SYS_STATE_READY,    // 就绪
    SYS_STATE_FLYING,   // 飞行中
    SYS_STATE_LANDING,  // 着陆
    SYS_STATE_ERROR,    // 错误
    SYS_STATE_DEBUG     // 调试
} sys_state_t;

typedef struct
{
    int16 *gyro_raw_data;                          // 陀螺仪原始数据指针
    int16 *acc_raw_data;                           // 加速度原始数据指针
    float gyro_ration;                             // 一阶互补滤波中的角速度滤波信任程度
    float acc_ration;                              // 一阶互补滤波中的加速度滤波信任程度
    float call_cycle;                              // 互补滤波函数的调用周期 单位：s(秒)
    float angle_temp;                              // 互补滤波中保存上一次计算值
    float mechanical_zero;                         // 机械零点
    float filtering_angle;                         // 滤波后角度
} Com_Flter_t;

#define RC_DEADZONE 2 //  遥感死区

//Luna的结构体定义
typedef struct {

    uint16_t Dist;
    uint16_t filter_Dist;
    uint16_t AMP;
    uint8_t RecieveFlag;
    uint16_t Tar_Dist;
}lidar;

//DL1B的结构体定义
typedef struct {

    uint16_t Dist;
    uint16_t filter_Dist;
}Tof_t;

//LC307的结构体定义
typedef struct {

    float Tar_x_dot;
    float Tar_y_dot;
    float x_dot;
    float y_dot;
    float x_pos;
    float y_pos;
} Flow_t;


#endif /* CODE_COMMON_TYPES_H_ */
