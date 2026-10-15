#ifndef __MW_ATTITUDE_H__
#define __MW_ATTITUDE_H__

#include "zf_common_headfile.h"
#include "common_types.h"

extern float twoKp_local;
extern int16 acc_x, acc_y;

// 初始化姿态状态
void attitude_init_states(void);

// 四元数解算并单独累加 yaw
void attitude_update_quat_yaw_integrate(const sensor_imu_t *imu, float dt);

// 基于陀螺+加速度互补的一阶低通滤波
void attitude_update_complementary_euler(const sensor_imu_t *imu, float dt);

// 获取当前欧拉姿态
void attitude_get_euler(attitude_t *attitude);

// 获取当前四元数
void quaternion_get(quaternion_t *q);

// 欧拉角转四元数转换函数
quaternion_t EulerToQuaternion(attitude_t *target_attitude);

// 获取当前获取四元数误差
quaternion_t Get_Quaternion_Error(quaternion_t q_curr, quaternion_t q_target);

// 四元数转欧拉角转换函数
void Quaternion_To_PID_Error(quaternion_t q_err, attitude_t *attitude);

// 等待四元数收敛，并将yaw置0(大致1s左右)
void wait_quaternion_ready(void);

// 消除陀螺仪零漂
void IMU_Check(int *err);

void IMU_Data_Get(sensor_imu_t *imu, attitude_t *gyro_rate);

void attitude_update_quat_yaw_integrate_optimized(const sensor_imu_t *imu, float dt);

float inv_sqrt_approx(float x);

// 快速平方根
float sqrt_approx(float x);

// 快速atan2近似
float atan2f_approx(float y, float x);

// 快速asin近似
float asinf_approx(float x);

// 数值限制函数
float clamp(float x, float min_val, float max_val);

#endif
