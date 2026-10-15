#include "mw_attitude.h"
#include <math.h>

// 当前姿态角
static attitude_t current_attitude = {0, 0, 0};

// 四元数
static quaternion_t current_quaternion = {1.0f, 0, 0, 0};

// 陀螺仪 Z 轴偏置估计（deg/s）
static float gyro_z_bias = 0.0f;

// 偏置更新速率（静止检测时的低通系数），可根据采样频率调整
static const float gyro_bias_alpha = 0.01f;

float twoKp_local = 2.0f; // 姿态补偿p

quaternion_t error_quaternion; // 四元数误差(check时获取其值)

int Gyro_err[3] = {0};   //下标0:x, 1:y, 2:z

/**
 * @brief 姿态解算初始化
 */
void attitude_init_states(void)
{
    current_attitude.roll = 0;
    current_attitude.pitch = 0;
    current_attitude.yaw = 0;

    current_quaternion.q0 = 1.0f;
    current_quaternion.q1 = 0;
    current_quaternion.q2 = 0;
    current_quaternion.q3 = 0;

    // 初始化目标姿态角
    target_attitude.pitch = 0.00f;
    target_attitude.roll = 0.00f;
    target_attitude.yaw = 0.00f;
}

// IMU 数据检查,陀螺仪校准
// @note 调用该函数前请确保IMU初始化,姿态初始化已完成
// 注意：确保陀螺仪初始化时不要动
void IMU_Check(int *err)
{
    int sum_x = 0.00, sum_y = 0.00, sum_z = 0.00;
    for (int i = 0; i < 500; i++)
    {
        imu660ra_get_gyro();

        sum_x += imu660ra_gyro_x;
        sum_y += imu660ra_gyro_y;
        sum_z += imu660ra_gyro_z;

        system_delay_ms(1);
    }
    err[0] = sum_x / 500;
    err[1] = sum_y / 500;
    err[2] = sum_z / 500;

}

/**
 * @brief 通过IMU数据更新飞行器姿态
 * 使用陀螺仪和加速度计数据融合来更新当前的姿态信息
 * 该函数实现了一个简化的姿态估计算法，结合陀螺仪积分和加速度计校正
 *
 * @param imu 指向传感器IMU数据结构的指针，包含陀螺仪和加速度计数据
 * @param dt 时间步长，单位秒，用于积分计算
 */
void attitude_update_complementary_euler(const sensor_imu_t *imu, float dt)
{
    if (imu == NULL || dt <= 0)
        return;

    // 陀螺仪数据单位转换: deg/s -> rad/s
    float gx = imu660ra_gyro_transition(imu->gyro_x);
    float gy = imu660ra_gyro_transition(imu->gyro_y);
    float gz = imu660ra_gyro_transition(imu->gyro_z);

    // 加速度计数据归一化
    float ax = imu660ra_acc_transition(imu->accel_x);
    float ay = imu660ra_acc_transition(imu->accel_y);
    float az = imu660ra_acc_transition(imu->accel_z);

    float acc_norm = sqrtf(ax * ax + ay * ay + az * az);
    if (acc_norm > 0)
    {
        ax /= acc_norm;
        ay /= acc_norm;
        az /= acc_norm;

        // 静止检测 -> 更新 Z 轴陀螺偏置（基于加速度计判断静止）
        // 由于没有磁力计，偏航角不可被加速度计观测，必须通过外部参考或在静止时估计偏置

        // 当加速度模接近 1g 并且角速度较小，认为处于静止或匀速状态
        float acc_g = acc_norm; // 已经归一化为 1g
        if (fabsf(acc_g - 1.0f) < 0.05f && fabsf(gx) < 1.0f && fabsf(gy) < 1.0f)
        {
            // 使用简单的一阶低通滤波更新偏置
            gyro_z_bias = (1.0f - gyro_bias_alpha) * gyro_z_bias + gyro_bias_alpha * gz;
        }
    }

    // 在积分前进行偏置补偿
    gz -= gyro_z_bias;

    // 简化的姿态更新 - 使用积分
    // 这里使用简单的欧拉角积分，实际应用中建议使用四元数或其他高级算法
    current_attitude.roll += gx * dt;
    current_attitude.pitch += gy * dt;
    current_attitude.yaw += gz * dt;

    // 使用加速度计进行修正（互补滤波）
    float alpha = 0.996f; // 滤波系数

    float roll_acc = atanf(ay / sqrtf(ax * ax + az * az)) * 180.0f / PI;
    float pitch_acc = asinf(-ax) * 180.0f / PI;

    current_attitude.roll = alpha * current_attitude.roll + (1.0f - alpha) * roll_acc;
    current_attitude.pitch = alpha * current_attitude.pitch + (1.0f - alpha) * pitch_acc;
}

/**
 * @brief 通过积分陀螺仪数据更新四元数姿态，特别处理偏航角的累积
 *
 * 该函数使用Mahony滤波算法，结合IMU传感器数据（陀螺仪和加速度计）来更新当前的姿态四元数。
 * 算法会校正陀螺仪Z轴的偏置，并使用加速度计数据对姿态进行校正。
 * 根据Is_Attitude_Used标志，决定是否将四元数转换为欧拉角（roll/pitch/yaw）。
 *
 * @param imu 指向传感器IMU数据结构体的指针，包含陀螺仪和加速度计数据
 * @param dt 时间步长，单位为秒，用于积分计算
 * @param Is_Attitude_Used 布尔标志，用于指示是否需要将四元数转换为欧拉角
 *                         如果为非零值，则仅更新四元数而不转换为欧拉角
 *                         如果为零值，则在更新四元数后转换为欧拉角并累积偏航角
 */
void attitude_update_quat_yaw_integrate(const sensor_imu_t *imu, float dt)
{
    if (imu == NULL || dt <= 0.0f)
        return;

    // 用于陀螺仪偏置修正
    static float gyro_z_bias_local = 0.0f;             // z轴偏置估计
    static const float gyro_bias_alpha_local = 0.01f; // z轴补偿低通滤波权重

    static const float twoKi_local = 0.0f; // 姿态补偿i

    static float integralFBx_local = 0.0f;
    static float integralFBy_local = 0.0f;
    static float integralFBz_local = 0.0f;

    // 读取原始陀螺（deg/s）与加速度（g）并归一化
    float gx_deg = imu660ra_gyro_transition(imu->gyro_x);
    float gy_deg = imu660ra_gyro_transition(imu->gyro_y);
    float gz_deg = imu660ra_gyro_transition(imu->gyro_z);

    float ax = imu660ra_acc_transition(imu->accel_x);
    float ay = imu660ra_acc_transition(imu->accel_y);
    float az = imu660ra_acc_transition(imu->accel_z);

    float acc_norm = sqrtf(ax * ax + ay * ay + az * az);
    if (acc_norm > 0.0f)
    {
        ax /= acc_norm;
        ay /= acc_norm;
        az /= acc_norm;
    }

    // 静止检测并更新 z 轴偏置（基于加速度接近 1g 且横向角速度小）
    if (acc_norm > 0.0f)
    {
        if (fabsf(acc_norm - 1.0f) < 0.05f && fabsf(gx_deg) < 1.0f && fabsf(gy_deg) < 1.0f)
        {
            gyro_z_bias_local = (1.0f - gyro_bias_alpha_local) * gyro_z_bias_local + gyro_bias_alpha_local * gz_deg;
        }
    }

    // 转为弧度并补偿 z 偏置（仅用于四元数积分），注意 yaw 累加使用 deg/s
    const float deg2rad = PI / 180.0f;
    float gx = gx_deg * deg2rad;
    float gy = gy_deg * deg2rad;
    float gz = (gz_deg - gyro_z_bias_local) * deg2rad;

    // Mahony 风格：估计重力方向
    float q0 = current_quaternion.q0, q1 = current_quaternion.q1, q2 = current_quaternion.q2, q3 = current_quaternion.q3;
    float vx = 2.0f * (q1 * q3 - q0 * q2);
    float vy = 2.0f * (q0 * q1 + q2 * q3);
    float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    // 误差（加速度测量与估计重力方向的叉积）
    float ex = (ay * vz - az * vy);
    float ey = (az * vx - ax * vz);
    float ez = (ax * vy - ay * vx);

    if (twoKi_local > 0.0f)
    {
        integralFBx_local += twoKi_local * ex * dt;
        integralFBy_local += twoKi_local * ey * dt;
        integralFBz_local += twoKi_local * ez * dt;
    }
    else
    {
        integralFBx_local = 0.0f;
        integralFBy_local = 0.0f;
        integralFBz_local = 0.0f;
    }

    // 仅修正 gx, gy（roll/pitch 校正），不修正 gz（yaw）
    gx += twoKp_local * ex + integralFBx_local;
    gy += twoKp_local * ey + integralFBy_local;

    // 四元数微分并积分
    float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qDot1 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
    float qDot2 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
    float qDot3 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

    q0 += qDot0 * dt;
    q1 += qDot1 * dt;
    q2 += qDot2 * dt;
    q3 += qDot3 * dt;

    // 归一化
    float recipNorm = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    current_quaternion.q0 = q0 * recipNorm;
    current_quaternion.q1 = q1 * recipNorm;
    current_quaternion.q2 = q2 * recipNorm;
    current_quaternion.q3 = q3 * recipNorm;

    // 由四元数计算 roll/pitch（deg）
    const float rad2deg = 180.0f / PI;
    current_attitude.roll = atan2f(2.0f * (current_quaternion.q0 * current_quaternion.q1 + current_quaternion.q2 * current_quaternion.q3), 1.0f - 2.0f * (current_quaternion.q1 * current_quaternion.q1 + current_quaternion.q2 * current_quaternion.q2)) * rad2deg;
    current_attitude.pitch = asinf(2.0f * (current_quaternion.q0 * current_quaternion.q2 - current_quaternion.q3 * current_quaternion.q1)) * rad2deg;

    // yaw 单独累加，使用补偿后的 deg/s 值
    current_attitude.yaw += (gz_deg - gyro_z_bias_local) * dt;
}

// 定义优化参数结构
typedef struct {
    float kp;               // 比例增益
    float ki;               // 积分增益
    float gyro_bias_alpha;  // 陀螺零偏更新系数
    float stationary_thresh; // 静止检测阈值(deg/s)
    float acc_valid_min;    // 加速度有效最小值(g)
    float acc_valid_max;    // 加速度有效最大值(g)
} AttitudeParams;

// 静态参数初始化
static AttitudeParams params = {
    .kp = 2.0f,
    .ki = 0.005f,
    .gyro_bias_alpha = 0.01f,
    .stationary_thresh = 1.0f,
    .acc_valid_min = 0.95f,
    .acc_valid_max = 1.05f
};

// 优化后的姿态解算函数
void attitude_update_quat_yaw_integrate_optimized(const sensor_imu_t *imu, float dt)
{
    if (imu == NULL || dt <= 0.0f)
        return;

    // 静态状态变量
    static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
    static float gyro_bias[3] = {0.0f, 0.0f, 0.0f};
    static float integral_fb[3] = {0.0f, 0.0f, 0.0f};
    static uint16_t stationary_cnt = 0;

    // 读取并转换传感器数据
    float gx_deg = imu->gyro_x;
    float gy_deg = imu->gyro_y;
    float gz_deg = imu->gyro_z;

    float ax = imu->accel_x;
    float ay = imu->accel_y;
    float az = imu->accel_z;

    // 加速度计有效性检查
    float acc_sq = ax*ax + ay*ay + az*az;
    if (acc_sq < 0.001f) return;  // 加速度太小，无效

    // 快速计算加速度模长（避免开方）
    float acc_mag = sqrt_approx(acc_sq);

    // 优化静止检测逻辑
    float gx_abs = fabsf(gx_deg);
    float gy_abs = fabsf(gy_deg);
    float gz_abs = fabsf(gz_deg);

    //动态校准
    bool is_stationary = (acc_mag > params.acc_valid_min &&
                         acc_mag < params.acc_valid_max &&
                         gx_abs < params.stationary_thresh &&
                         gy_abs < params.stationary_thresh &&
                         gz_abs < params.stationary_thresh);

    if (is_stationary && !throttle_Flag) {
        stationary_cnt++;
        if (stationary_cnt > 40) {  // 连续50次静止才更新零偏
            // 低通滤波更新三轴零偏
            gyro_bias[0] = (1.0f - params.gyro_bias_alpha) * gyro_bias[0] +
                           params.gyro_bias_alpha * gx_deg;
            gyro_bias[1] = (1.0f - params.gyro_bias_alpha) * gyro_bias[1] +
                           params.gyro_bias_alpha * gy_deg;
            gyro_bias[2] = (1.0f - params.gyro_bias_alpha) * gyro_bias[2] +
                           params.gyro_bias_alpha * gz_deg;
        }
    } else {
        stationary_cnt = 0;  // 运动状态重置计数
    }

    // 转换为弧度并补偿零偏
    const float deg2rad = 0.01745329252f;  // π/180
    float gx = (gx_deg - gyro_bias[0]) * deg2rad;
    float gy = (gy_deg - gyro_bias[1]) * deg2rad;
    float gz = (gz_deg - gyro_bias[2]) * deg2rad;

    // 归一化加速度（使用快速归一化）
    float recip_norm = 1.0f / acc_mag;
    ax *= recip_norm;
    ay *= recip_norm;
    az *= recip_norm;

    // 使用重力向量估计（避免重复计算）
    // 从当前四元数估计重力方向
    float vx = 2.0f * (q1 * q3 - q0 * q2);
    float vy = 2.0f * (q0 * q1 + q2 * q3);
    float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    // 计算误差向量（叉积）
    float ex = (ay * vz - az * vy);
    float ey = (az * vx - ax * vz);
    float ez = 0;
//    float ez = (ax * vy - ay * vx);

    // 积分项更新（只在静止或低速时更新）
    if (params.ki > 0.0f) {
        // 使用误差的积分，避免积分饱和
        integral_fb[0] += params.ki * ex * dt;
        integral_fb[1] += params.ki * ey * dt;
        integral_fb[2] += params.ki * ez * dt;

        // 积分限幅
        const float integral_limit = 0.1f;
        integral_fb[0] = clamp(integral_fb[0], -integral_limit, integral_limit);
        integral_fb[1] = clamp(integral_fb[1], -integral_limit, integral_limit);
        integral_fb[2] = clamp(integral_fb[2], -integral_limit, integral_limit);
    }

    // 应用比例和积分修正
    // 注意：yaw轴（gz）的修正要谨慎，通常只用积分项
    gx += params.kp * ex + integral_fb[0];
    gy += params.kp * ey + integral_fb[1];
    gz += integral_fb[2];  // yaw轴只加积分项

    // 四元数更新（使用优化计算）
    // 预先计算0.5 * dt
    float half_dt = 0.5f * dt;

    // 四元数微分方程
    float qDot0 = half_dt * (-q1 * gx - q2 * gy - q3 * gz);
    float qDot1 = half_dt * ( q0 * gx + q2 * gz - q3 * gy);
    float qDot2 = half_dt * ( q0 * gy - q1 * gz + q3 * gx);
    float qDot3 = half_dt * ( q0 * gz + q1 * gy - q2 * gx);

    // 更新四元数
    q0 += qDot0;
    q1 += qDot1;
    q2 += qDot2;
    q3 += qDot3;

    // 快速四元数归一化
    float norm = q0*q0 + q1*q1 + q2*q2 + q3*q3;
    if (norm > 0.0f) {
        // 使用快速平方根倒数
        float inv_norm = inv_sqrt_approx(norm);
        q0 *= inv_norm;
        q1 *= inv_norm;
        q2 *= inv_norm;
        q3 *= inv_norm;
    } else {
        // 归一化失败，重置为单位四元数
        q0 = 1.0f; q1 = q2 = q3 = 0.0f;
    }

    // 计算欧拉角（使用优化计算）
    const float rad2deg = 57.2957795131f;  // 180/π

    // Roll (x-axis rotation)
    float sinr_cosp = 2.0f * (q0 * q1 + q2 * q3);
    float cosr_cosp = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
    float roll_rad = atan2f_approx(sinr_cosp, cosr_cosp);

    // Pitch (y-axis rotation)
    float sinp = 2.0f * (q0 * q2 - q3 * q1);
    float pitch_rad = 0.0f;
    if (fabsf(sinp) >= 1.0f) {
        pitch_rad = copysignf(1.57079632679f, sinp);  // π/2
    } else {
        pitch_rad = asinf_approx(sinp);
    }

    // Yaw (z-axis rotation)
    float siny_cosp = 2.0f * (q0 * q3 + q1 * q2);
    float cosy_cosp = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
    float yaw_rad = atan2f_approx(siny_cosp, cosy_cosp);

    // 13. 更新全局变量
    current_quaternion.q0 = q0;
    current_quaternion.q1 = q1;
    current_quaternion.q2 = q2;
    current_quaternion.q3 = q3;

    current_attitude.roll = roll_rad * rad2deg;
    current_attitude.pitch = pitch_rad * rad2deg;
    current_attitude.yaw = yaw_rad * rad2deg;

}

/**
 * @brief 获取当前姿态角
 */
void attitude_get_euler(attitude_t *attitude)
{
    if (attitude == NULL)
        return;

    attitude->roll = current_attitude.roll;
    attitude->pitch = current_attitude.pitch;
    attitude->yaw = current_attitude.yaw;
}

/**
 * @brief 获取当前四元数
 */
void quaternion_get(quaternion_t *q)
{
    if (q == NULL)
        return;

    q->q0 = current_quaternion.q0;
    q->q1 = current_quaternion.q1;
    q->q2 = current_quaternion.q2;
    q->q3 = current_quaternion.q3;
}

/**
 * @brief 将欧拉角转换为四元数
 *
 * 该函数将给定的滚转角、俯仰角和偏航角（弧度制）转换为对应的四元数表示。
 * 使用Z-Y-X的旋转顺序（偏航-俯仰-滚转）进行转换。
 *
 * @param roll_rad 滚转角（绕X轴旋转），单位为弧度
 * @param pitch_rad 俯仰角（绕Y轴旋转），单位为弧度
 * @param yaw_rad 偏航角（绕Z轴旋转），单位为弧度
 * @return 返回表示相同旋转的四元数结构体
 */
quaternion_t EulerToQuaternion(attitude_t *target_attitude)
{
    quaternion_t q;

    // 1. 将欧拉角从度转为弧度
    const float deg2rad = PI / 180.0f;
    float roll_rad = target_attitude->roll * deg2rad;
    float pitch_rad = target_attitude->pitch * deg2rad;
    float yaw_rad = target_attitude->yaw * deg2rad;

    // 2. 计算半角
    float half_roll = roll_rad * 0.5f;
    float half_pitch = pitch_rad * 0.5f;
    float half_yaw = yaw_rad * 0.5f;

    // 3. 提前计算三角函数
    float cr = cosf(half_roll);
    float sr = sinf(half_roll);
    float cp = cosf(half_pitch);
    float sp = sinf(half_pitch);
    float cy = cosf(half_yaw);
    float sy = sinf(half_yaw);

    // 4. 根据 Z-Y-X 顺序合成四元数
    q.q0 = cr * cp * cy + sr * sp * sy;
    q.q1 = sr * cp * cy - cr * sp * sy;
    q.q2 = cr * sp * cy + sr * cp * sy;
    q.q3 = cr * cp * sy - sr * sp * cy;

    return q;
}

// 获取四元数误差（目标 - 当前）
quaternion_t Get_Quaternion_Error(quaternion_t q_curr, quaternion_t q_target)
{
    quaternion_t q_err;

    // 1. 计算 q_curr 的共轭
    float inv_q0 = q_curr.q0;
    float inv_q1 = -q_curr.q1;
    float inv_q2 = -q_curr.q2;
    float inv_q3 = -q_curr.q3;

    // 2. 四元数乘法: error = inv_curr * target
    q_err.q0 = inv_q0 * q_target.q0 - inv_q1 * q_target.q1 - inv_q2 * q_target.q2 - inv_q3 * q_target.q3;
    q_err.q1 = inv_q0 * q_target.q1 + inv_q1 * q_target.q0 + inv_q2 * q_target.q3 - inv_q3 * q_target.q2;
    q_err.q2 = inv_q0 * q_target.q2 - inv_q1 * q_target.q3 + inv_q2 * q_target.q0 + inv_q3 * q_target.q1;
    q_err.q3 = inv_q0 * q_target.q3 + inv_q1 * q_target.q2 - inv_q2 * q_target.q1 + inv_q3 * q_target.q0;

    // 3. 最短路径处理
    // 如果实部 w < 0，说明这个旋转走的是"远路"（超过180度），
    // 此时将整个四元数取反，效果等价但路径最短。
    if (q_err.q0 < 0.0f)
    {
        q_err.q0 = -q_err.q0;
        q_err.q1 = -q_err.q1;
        q_err.q2 = -q_err.q2;
        q_err.q3 = -q_err.q3;
    }

    return q_err;
}

/**
 * @brief 将四元数误差转换为PID控制器的欧拉角误差
 *
 * 该函数将表示姿态误差的四元数转换为roll、pitch、yaw三个轴向的误差值，
 * 用于PID控制器的输入。转换过程中，四元数的x、y、z分量被乘以2作为对应轴的误差。
 *
 * @param q_err 输入的四元数误差，其中q0、q1、q2分别对应x、y、z轴的误差分量
 * @param attitude 输出的姿态结构体指针，用于存储转换后的roll、pitch、yaw误差值
 * @return 无
 * @note 输出的attitude为弧度制，使用时勿当其为欧拉角进行PID处理
 */
void Quaternion_To_PID_Error(quaternion_t q_err, attitude_t *attitude)
{
    // 四元数误差的 xyz 分量乘以 2 作为弧度制的误差向量
    // 输出单位：弧度（rad），范围约 [-pi, pi]
    // 注意：这些是角速度控制的输入，不是欧拉角
    attitude->roll = 2.0f * q_err.q1;  // X轴旋转误差
    attitude->pitch = 2.0f * q_err.q2; // Y轴旋转误差
    attitude->yaw = 2.0f * q_err.q3;   // Z轴旋转误差
}

// 等待四元数或欧拉角收敛，并将yaw置0(大致1s左右)
void wait_quaternion_ready(void)
{
    imu660ra_get_acc();
    imu660ra_get_gyro();
    for (uint16_t i = 0; i < 500; i++)
    {
        sensor_imu_t imu = {
            .accel_x = imu660ra_acc_x,
            .accel_y = imu660ra_acc_y,
            .accel_z = imu660ra_acc_z,
            .gyro_x = imu660ra_gyro_x,
            .gyro_y = imu660ra_gyro_y,
            .gyro_z = imu660ra_gyro_z,
        };
        attitude_update_complementary_euler(&imu, 0.002);
        attitude_update_quat_yaw_integrate(&imu, 0.002);
        system_delay_ms(2);
    }
    current_attitude.yaw = 0;
}

Butterworth_Struct gyro_filter_X; // X轴陀螺仪滤波器实例化
Butterworth_Struct gyro_filter_Y;
Butterworth_Struct gyro_filter_Z;

void IMU_Data_Get(sensor_imu_t *imu, attitude_t *gyro_rate)
{
    // 静态变量保存上一次滤波值
    static float pre_gyro_x = 0, pre_gyro_y = 0, pre_gyro_z = 0;

    imu660ra_get_acc();
    imu660ra_get_gyro();

    // 减去角速度偏置
    imu660ra_gyro_x -= Gyro_err[0];
    imu660ra_gyro_y -= Gyro_err[1];
    imu660ra_gyro_z -= Gyro_err[2];

//    imu660ra_acc_x -= 40;
//    imu660ra_acc_y += 15;

    imu660ra_gyro_z = 10 * (imu660ra_gyro_z / 10);

    // 转换为浮点数
    float gyro_x = (float)imu660ra_gyro_x;
    float gyro_y = -(float)imu660ra_gyro_y;
    float gyro_z = -(float)imu660ra_gyro_z;
    float acc_x  = (float)imu660ra_acc_x;
    float acc_y  = -(float)imu660ra_acc_y;
    float acc_z  = -(float)imu660ra_acc_z;

    // 在浮点数域做死区处理
    const float DEADZONE = 5.0f;
    if(fabsf(gyro_x) <= DEADZONE) gyro_x = 0.0f;
    if(fabsf(gyro_y) <= DEADZONE) gyro_y = 0.0f;
    if(fabsf(gyro_z) <= DEADZONE) gyro_z = 0.0f;

    // 加速度卡尔曼滤波
    acc_x = kalman_acc_x(acc_x);
    acc_y = kalman_acc_y(acc_y);
    acc_z = kalman_acc_z(acc_z);

    // 角速度二阶巴特沃斯低通滤波
//    gyro_x = Butterworth_Update(&gyro_filter_X, gyro_x);
//    gyro_y = Butterworth_Update(&gyro_filter_Y, gyro_y);
//    gyro_z = Butterworth_Update(&gyro_filter_Z, gyro_z);

    gyro_x = gyro_x * 0.25f + pre_gyro_x * 0.75f;
    gyro_y = gyro_y * 0.25f + pre_gyro_y * 0.75f;
    gyro_z = gyro_z * 0.25f + pre_gyro_z * 0.75f;

    // 更新历史值
    pre_gyro_x = gyro_x;
    pre_gyro_y = gyro_y;
    pre_gyro_z = gyro_z;

    // 先进行单位转换，再赋值
    imu->accel_x = imu660ra_acc_transition(acc_x);
    imu->accel_y = imu660ra_acc_transition(acc_y);
    imu->accel_z = imu660ra_acc_transition(acc_z);
    imu->gyro_x  = imu660ra_gyro_transition(gyro_x);
    imu->gyro_y  = imu660ra_gyro_transition(gyro_y);
    imu->gyro_z  = imu660ra_gyro_transition(gyro_z);

    // 注意轴对应关系
    gyro_rate->pitch = imu660ra_gyro_transition(gyro_y);
    gyro_rate->roll  = imu660ra_gyro_transition(gyro_x);
    gyro_rate->yaw   = imu660ra_gyro_transition(gyro_z);
}

// 快速平方根近似（Quake III的快速逆平方根算法）
float inv_sqrt_approx(float x) {
    if (x <= 0.0f) return 0.0f;

    float xhalf = 0.5f * x;
    int i = *(int*)&x;             // 将浮点数看作整数
    i = 0x5f3759df - (i >> 1);     // 魔数
    x = *(float*)&i;               // 转换回浮点数

    // 一次牛顿迭代
    x = x * (1.5f - xhalf * x * x);
    return x;
}

// 快速平方根
float sqrt_approx(float x) {
    if (x <= 0.0f) return 0.0f;
    return x * inv_sqrt_approx(x);
}

// 快速atan2近似
float atan2f_approx(float y, float x) {
    if (x == 0.0f) {
        if (y > 0.0f) return 1.57079632679f;  // π/2
        if (y < 0.0f) return -1.57079632679f; // -π/2
        return 0.0f;
    }

    float atan = 0.0f;
    float z = y / x;

    if (fabsf(z) < 1.0f) {
        atan = z / (1.0f + 0.28f * z * z);
        if (x < 0.0f) {
            if (y < 0.0f) atan -= 3.1415926535f;
            else atan += 3.1415926535f;
        }
    } else {
        atan = 1.57079632679f - z / (z * z + 0.28f);
        if (y < 0.0f) atan -= 3.1415926535f;
    }

    return atan;
}

// 快速asin近似
float asinf_approx(float x) {
    if (x < -1.0f) x = -1.0f;
    if (x > 1.0f) x = 1.0f;

    // 多项式近似
    float x2 = x * x;
    float x3 = x2 * x;
    float x5 = x3 * x2;

    return x + (x3 / 6.0f) + (3.0f * x5 / 40.0f);
}

// 数值限制函数
float clamp(float x, float min_val, float max_val) {
    if (x < min_val) return min_val;
    if (x > max_val) return max_val;
    return x;
}



