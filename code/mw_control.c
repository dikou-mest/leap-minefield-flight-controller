#include "mw_control.h"
#include <math.h>

// 全局控制系统实例
control_system_t g_control_sys;
motor_speed_t motor_speed;
motor_pwm_t motor_pwm;

// 辅助函数
static float constrain_float_local(float value, float min_val, float max_val)
{
    if (value < min_val)
        return min_val;
    else if (value > max_val)
        return max_val;
    return value;
}

// 限值函数
static int16_t constrain_int16_local(int16_t value, int16_t min_val, int16_t max_val)
{
    if (value < min_val)
        return min_val;
    else if (value > max_val)
        return max_val;
    return value;
}

/**
 * @brief 初始化 PID 控制器
 */
void pid_init(pid_controller_t *pid, float kp, float ki, float kd, float max_integral, float max_output, float sep_threshold)
{
    if (!pid)
        return;

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->POut = 0.0f;
    pid->IOut = 0.0f;
    pid->DOut = 0.0f;
    pid->Actual = 0.0f;
    pid->integral = 0.0f;
    pid->last_error = 0.0f;
    pid->last_last_error = 0.0f;
    pid->Last_Act = 0.0f;
    pid->max_integral = max_integral;
    pid->max_output = max_output;
    pid->sep_threshold = sep_threshold;
}

/**
 * @brief 角度环PID 计算更新
 */
float Angle_pid_update(pid_controller_t *pid, float error, float dt)
{
    if (!pid || dt <= 0.0f)
        return 0.0f;

    // 比例项
    pid->POut = pid->kp * error;

    // 积分项（带抗饱和）
    // 积分分离
    if(pid->ki != 0)
    {
        if (fabsf(error) <= pid->sep_threshold) //死区  && fabsf(error) >= 0.6f
        {
            pid->integral += error * dt;
        }
//        else if (fabsf(error) < 0.6f)
//        {
            // 在死区内，保持积分不变
            // 这样可以消除微小静差，又不会导致积分饱和
//            pid->integral = 0;
//            pid->integral += error * 0.5 * dt;
//        }
//        else
//        {
//            // 大误差时，重置积分
//            pid->integral = 0;
//        }
    }
    else
        pid->integral = 0;

    pid->integral = constrain_float_local(pid->integral, -pid->max_integral, pid->max_integral);
    pid->IOut = pid->ki * pid->integral;

    // 微分项
    pid->DOut = pid->kd * (error - pid->last_error) / dt;
    pid->last_error = error;

    // 总输出并限幅
    pid->Out = pid->POut + pid->IOut + pid->DOut;
    pid->Out = constrain_float_local(pid->Out, -pid->max_output, pid->max_output);

    return pid->Out;
}

/**
 * @brief 角速度环PID 计算更新
 */
float Rate_pid_update(pid_controller_t *pid, float error, float dt)
{
    float d_alpha = 1.0;
    float derivative = 0;
    static float last_derivative = 0;

    if (!pid || dt <= 0.0f)
        return 0.0f;

    // 比例项
    pid->POut = pid->kp * error;

    // 积分项（带抗饱和）
    // 积分分离
    if(pid->ki != 0)
    {
        if (fabsf(error) <= pid->sep_threshold && fabsf(error) > 1.3f) //死区 && fabsf(error) > 1.3f
        {
            pid->integral += error * dt;
        }
//        else if (fabsf(error) <= 2.0f)
//        {
//              在死区内，保持积分不变
//              这样可以消除微小静差，又不会导致积分饱和
//            pid->integral += error * 0.3 * dt;
//            pid->integral = 0;
//
//        }
//        else
//        {
//              大误差时，重置积分
//            pid->integral += error * 0.2 * dt;
//            pid->integral = 0;
//        }
    }

    pid->integral = constrain_float_local(pid->integral, -pid->max_integral, pid->max_integral);
    pid->IOut = pid->ki * pid->integral;

    // 微分项(微分先行 + 不完全微分)
    derivative = (error - pid->last_error) / dt;
    pid->last_error = error;

//    derivative = - (pid->Actual - pid->Last_Act) / dt;
//    pid->Last_Act = pid->Actual;

    derivative = d_alpha * derivative + (1 - d_alpha) * last_derivative;
    last_derivative = derivative;

    pid->DOut = pid->kd * derivative;

    // 总输出并限幅
    pid->Out = pid->POut + pid->IOut + pid->DOut;
    pid->Out = constrain_float_local(pid->Out, -pid->max_output, pid->max_output);

    return pid->Out;
}

/**
 * @brief 光流速度环PID 计算更新
 */
float flow_pid_update(pid_controller_t *pid, float error, float dt)
{
    float d_alpha = 1.0;
    float derivative = 0;
    static float last_derivative = 0;

    if (!pid || dt <= 0.0f)
        return 0.0f;

    // 比例项
    pid->POut = pid->kp * error;

    // 积分项（带抗饱和）
    // 积分分离
    if(pid->ki != 0)
    {
        if (fabsf(error) <= pid->sep_threshold && fabsf(error) > 2.0f) //死区 && fabsf(error) > 1.3f
        {
            pid->integral += error * dt;
        }
    }

    pid->integral = constrain_float_local(pid->integral, -pid->max_integral, pid->max_integral);
    pid->IOut = pid->ki * pid->integral;

    // 微分项
    derivative = (error - pid->last_error) / dt;
    pid->last_error = error;

//    derivative = - (pid->Actual - pid->Last_Act);
//    pid->Last_Act = pid->Actual;

    derivative = d_alpha * derivative + (1 - d_alpha) * last_derivative;
    last_derivative = derivative;

    pid->DOut = pid->kd * derivative;

    // 总输出并限幅
    pid->Out = pid->POut + pid->IOut + pid->DOut;
    pid->Out = constrain_float_local(pid->Out, -pid->max_output, pid->max_output);

    return pid->Out;
}

/**
 * @brief 高度环PID 计算更新
 */
float Height_pid_update(pid_controller_t *pid, float error, float dt)
{
    float d_alpha = 1.0;
    float derivative = 0;
    static float last_derivative = 0;

    if (!pid || dt <= 0.0f)
        return 0.0f;

    // 比例项
    pid->POut = pid->kp * error;

    // 积分项（带抗饱和）
    // 积分分离
    if(pid->ki != 0)
    {
        if (fabsf(error) <= pid->sep_threshold) //死区  && fabsf(error) >= 2.0f
        {
            pid->integral += error * dt;
        }
    }
    else
        pid->integral = 0;

    pid->integral = constrain_float_local(pid->integral, -pid->max_integral, pid->max_integral);
    pid->IOut = pid->ki * pid->integral;

//    derivative = (error - pid->last_error) / dt;
//    pid->last_error = error;

    derivative = - (pid->Actual - pid->Last_Act) / dt;
    pid->Last_Act = pid->Actual;

    derivative = d_alpha * derivative + (1 - d_alpha) * last_derivative;
    last_derivative = derivative;

    pid->DOut = pid->kd * derivative;

    // 总输出并限幅
    pid->Out = pid->POut + pid->IOut + pid->DOut;
    pid->Out = constrain_float_local(pid->Out, -pid->max_output, pid->max_output);

    return pid->Out;
}

/**
 * @brief 复位 PID 控制器,使电机怠速(处于地上)时不会因为地不平而积分累加
 */
void all_pid_reset(void)
{
    g_control_sys.pid_pitch_angle.integral = 0.0f;
    g_control_sys.pid_roll_angle.integral = 0.0f;
    g_control_sys.pid_yaw_angle.integral = 0.0f;

    g_control_sys.pid_pitch_rate.integral = 0.0f;
    g_control_sys.pid_roll_rate.integral = 0.0f;
    g_control_sys.pid_yaw_rate.integral = 0.0f;

//    g_control_sys.pid_q1.integral = 0.0f;
//    g_control_sys.pid_q2.integral = 0.0f;
//    g_control_sys.pid_q3.integral = 0.0f;
}

/**
 * @brief 控制系统初始化(pid初始化)
 */
void control_init(void)
{
    // 定高环（并联）
    //                                       Kp      Ki       Kd     integral  output   sep_threshold
    pid_init(&g_control_sys.pid_altitude,    0.36f,   0.18f,   0.06f,  10000.0f,  120.0f,  1350.0f);
    g_control_sys.altitude_base_throttle  =  530.0f; // 悬停油门基准值，需根据实际调整
    g_control_sys.pid_altitude.Target     =  1250;     //单位mm

    // 光流速度环（外环）
    // 输出单位：角度，用于下一级（角度环）的输入
    //                                       Kp        Ki        Kd      integral  output   sep_threshold
    pid_init(&g_control_sys.pid_pitch_flow,  0.072f,   0.005f,   0.00f,   500.0f,    10.0f,   80.0f);
    pid_init(&g_control_sys.pid_roll_flow,   0.072f,   0.005f,   0.00f,   500.0f,    10.0f,   80.0f);

    // 角度环（外环）
    // 输出单位：rad/s，用于下一级（角速度环）的输入
    //                                       Kp      Ki      Kd     integral  output   sep_threshold
    pid_init(&g_control_sys.pid_roll_angle,  10.5f,   0.0f,   0.0f,  2000.0f,   200.0f,   80.0f);
    pid_init(&g_control_sys.pid_pitch_angle, 11.0f,   0.0f,   0.0f,  8000.0f,   200.0f,   70.0f);
    pid_init(&g_control_sys.pid_yaw_angle,   8.5f,   0.0f,   0.0f,  2000.0f,   200.0f,   180.0f);

    // 角速度环（内环）
    // 输出单位：无人机控制力矩指令，最终混控为电机 PWM
    //                                       Kp        Ki         Kd        integral  output   sep_threshold
    pid_init(&g_control_sys.pid_roll_rate,   0.92f,    0.05f,     0.01f,   1500.0f,  300.0f,  200.0f);
    pid_init(&g_control_sys.pid_pitch_rate,  0.95f,    0.05f,     0.017f,   1500.0f,  300.0f,  200.0f);
    pid_init(&g_control_sys.pid_yaw_rate,    0.75f,    0.08f,    0.00f,    1500.0f,   300.0f,  100);

}

/*
 * @brief 三层串级 PID 控制
 *
 * 层级关系：
 * 1. 定高环（并联）：基础油门
 * 2. 角度环（外环）：目标欧拉角 → 目标角速度
 * 3. 角速度环（内环）：目标角速度 → 力矩指令（最终 PWM）

void control_cascade_pid(
    float altitude, float altitude_target,
    const attitude_t *attitude_current,
    const attitude_t *attitude_target,
    const attitude_t *gyro_rate,
    motor_speed_t *motor_speed,
    float dt)
{
    if (!attitude_current || !attitude_target || !gyro_rate || !motor_speed)
        return;
    if (dt <= 0.0f)
        return;

    // ===== 第 1 层：定高环（并联主路）=====
    float altitude_error = altitude_target - altitude;
    float altitude_output = pid_update(&g_control_sys.pid_altitude, altitude_error, dt);

    // 基础油门 = 悬停基准 + 定高 PID 输出
    float base_throttle = g_control_sys.altitude_base_throttle + altitude_output;
    base_throttle = constrain_float_local(base_throttle, 0.0f, 1000.0f);

    // ===== 第 2 层：角度环（外环，Z-Y-X 顺序）=====
    float roll_angle_error = attitude_target->roll - attitude_current->roll;
    float pitch_angle_error = attitude_target->pitch - attitude_current->pitch;
    float yaw_angle_error = attitude_target->yaw - attitude_current->yaw;

    // 处理 yaw 角的环绕（如果 yaw 差超过 180°，走短路）
    if (yaw_angle_error > 180.0f)
        yaw_angle_error -= 360.0f;
    if (yaw_angle_error < -180.0f)
        yaw_angle_error += 360.0f;

    // 角度 PID 输出为目标角速度（rad/s）
    // 一般做法是 angle_error(deg) × Kp = rate_cmd(rad/s)
    // 调参时 Kp 的单位自动处理了这个转换
    float roll_rate_cmd = pid_update(&g_control_sys.pid_roll_angle, roll_angle_error, dt);
    float pitch_rate_cmd = pid_update(&g_control_sys.pid_pitch_angle, pitch_angle_error, dt);
    float yaw_rate_cmd = pid_update(&g_control_sys.pid_yaw_angle, yaw_angle_error, dt);

    // 保存当前目标角速度（可用于调试或其他用途）
    g_control_sys.roll_rate_cmd = roll_rate_cmd;
    g_control_sys.pitch_rate_cmd = pitch_rate_cmd;
    g_control_sys.yaw_rate_cmd = yaw_rate_cmd;

    // ===== 第 3 层：角速度环（内环）=====
    float roll_rate_error = roll_rate_cmd - gyro_rate->roll;
    float pitch_rate_error = pitch_rate_cmd - gyro_rate->pitch;
    float yaw_rate_error = yaw_rate_cmd - gyro_rate->yaw;

    // 角速度 PID 输出为力矩指令
    float roll_out = pid_update(&g_control_sys.pid_roll_rate, roll_rate_error, dt);
    float pitch_out = pid_update(&g_control_sys.pid_pitch_rate, pitch_rate_error, dt);
    float yaw_out = pid_update(&g_control_sys.pid_yaw_rate, yaw_rate_error, dt);

    // ===== 电机混控 =====
    control_motor_mixer(base_throttle, roll_out, pitch_out, yaw_out, motor_speed);
}
*/

/*---------------将各个pid分别写成独立函数------------------*/

uint8 altitude_Target_Flag = 0;
int16_t altitude_Target = 150;

/*
 * @brief 高度控制环（最外层并联路）
 * 输入目标高度与当前高度，输出基础油门值
 */
float control_update_Height_loop(Tof_t *Tof, float dt)
{

    int16_t Height_error = altitude_Target - Tof->filter_Dist;

    //微分先行
    g_control_sys.pid_altitude.Actual = Tof->filter_Dist;

    float Height_output = Height_pid_update(&g_control_sys.pid_altitude, Height_error, dt);

    // 限制在有效电机占空比范围内
    return constrain_float_local(Height_output, -150.0f, 150.0f);
}

float FLOW_POS_KP_X = 0.6f;
float FLOW_POS_KP_Y = 0.6f;
float FLOW_POS_KD = 0.0f;
float FLOW_POS_FF = 0.0;
float FF_pos_y = 0, FF_pos_x = 0;

/*
 * @brief 光流控制环
 * 输入目标角速度与当前速度，输出目标角度
 */
void control_update_flow_loop(Flow_t *flow, attitude_t *Target, float dt)
{
//    static uint8 pos_cnt = 0;
//    pos_cnt ++;

    if(target_x < 5 && target_x > -5)
    {
        target_x = 0;
    }
    if(target_y < 5 && target_y > -5)
    {
        target_y = 0;
    }

    int16 pos_y_error = - (target_x - 8.0f); // + (currnet_attitude.roll * 1.2f)
    int16 pos_x_error = (target_y); // - (currnet_attitude.pitch * 1.5f)

    static float target_roll = 0.0f;
    static float target_pitch = 0.0f;
    static float Last_x_dot_err = 0.0f;
    static float Last_y_dot_err = 0.0f;

//    if(pos_cnt >= 2)
//    {
//        if(pos_x_error > 15)
//        {
//            pos_x_error = 28;
//        }
//        else if(pos_x_error < -15)
//        {
//            pos_x_error = -28;
//        }
//        else
//        {
//            pos_x_error /= 5;
//            pos_x_error *= 5;
//        }
//
//        if(pos_y_error > 15)
//        {
//            pos_y_error = 28;
//        }
//        else if(pos_y_error < -15)
//        {
//            pos_y_error = -28;
//        }
//        else
//        {
//            pos_y_error /= 5;
//            pos_y_error *= 5;
//        }


        flow->Tar_x_dot = pos_x_error * FLOW_POS_KP_X + (pos_x_error - Last_x_dot_err) * FLOW_POS_KD;
        flow->Tar_y_dot = pos_y_error * FLOW_POS_KP_Y + (pos_y_error - Last_y_dot_err) * FLOW_POS_KD;

        Last_y_dot_err = pos_y_error;
        Last_x_dot_err = pos_x_error;

//        pos_cnt = 0;
//    }


    float dot_x_error = (flow->Tar_x_dot) - flow->x_dot;
    float dot_y_error = (flow->Tar_y_dot) - flow->y_dot;

    target_pitch = flow_pid_update(&g_control_sys.pid_pitch_flow, dot_x_error, dt);
    target_roll = flow_pid_update(&g_control_sys.pid_roll_flow, dot_y_error, dt);

//    if(target_roll < 1 && target_roll > -1)
//    {
//        target_roll = -1.5; + 6.0f;
//    }


    Target->pitch = target_pitch;
    Target->roll  = target_roll;

}

/**
 * @brief 角度控制外环
 * 输入目标姿态与当前姿态，输出目标角速度 (Rate Command)
 */
void control_update_angle_loop(const attitude_t *target, const attitude_t *current,
                               attitude_t *rate_cmd_out, float dt)
{

    float roll_angle_error = (target->roll + 2.0f) - current->roll;
    float pitch_angle_error = (target->pitch + 1.6f) - current->pitch;
    float yaw_angle_error = target->yaw - current->yaw;

    // 处理 yaw 角的环绕（180度最短路径）
    if (yaw_angle_error > 180.0f)
        yaw_angle_error -= 360.0f;
    if (yaw_angle_error < -180.0f)
        yaw_angle_error += 360.0f;

    // 计算目标角速度
    rate_cmd_out->roll = Angle_pid_update(&g_control_sys.pid_roll_angle, roll_angle_error, dt);
    rate_cmd_out->pitch = Angle_pid_update(&g_control_sys.pid_pitch_angle, pitch_angle_error, dt);
    rate_cmd_out->yaw = Angle_pid_update(&g_control_sys.pid_yaw_angle, yaw_angle_error, dt);

    // 赋值给全局变量用于日志记录或观察
    g_control_sys.roll_rate_cmd = rate_cmd_out->roll;
    g_control_sys.pitch_rate_cmd = rate_cmd_out->pitch;
    g_control_sys.yaw_rate_cmd = rate_cmd_out->yaw;
}

/**
 * @brief 四元数姿态外环
 * @param q_target  目标姿态四元数
 * @param q_current 当前姿态四元数（来自 IMU 融合）
 * @param rate_cmd  输出：目标角速度 (rad/s)
 */
//void control_update_quaternion_loop(const quaternion_t *q_target, const quaternion_t *q_current,
//                                    attitude_t *rate_cmd, float dt)
//{
//    if (!q_target || !q_current || !rate_cmd)
//        return;
//
//    quaternion_t q_err = Get_Quaternion_Error(*q_current, *q_target);
//    attitude_t attitude_error;
//    Quaternion_To_PID_Error(q_err, &attitude_error);
//    // 4. 将误差转化为目标角速度
//    // 当误差较小时，q_err 的 x, y, z 近似等于旋转角的 1/2
//    // 我们将其输入到比例控制器中 (Kp)
//    rate_cmd->roll = pid_update(&g_control_sys.pid_q1, attitude_error.roll, dt);
//    rate_cmd->pitch = pid_update(&g_control_sys.pid_q2, attitude_error.pitch, dt);
//    rate_cmd->yaw = pid_update(&g_control_sys.pid_q3, attitude_error.yaw, dt);
//
//    // 记录调试数据
//    g_control_sys.roll_rate_cmd = rate_cmd->roll;
//    g_control_sys.pitch_rate_cmd = rate_cmd->pitch;
//    g_control_sys.yaw_rate_cmd = rate_cmd->yaw;
//}

/**
 * @brief 角速度控制内环
 * 输入目标角速度与陀螺仪实际角速度，输出三轴控制量
 */
void control_update_rate_loop(const attitude_t *rate_cmd, const attitude_t *gyro_rate,
                              float *r_out, float *p_out, float *y_out, float dt)
{
    float roll_rate_error = rate_cmd->roll - gyro_rate->roll;
    float pitch_rate_error = rate_cmd->pitch - gyro_rate->pitch;
    float yaw_rate_error = rate_cmd->yaw - gyro_rate->yaw;

    g_control_sys.pid_roll_rate.Actual = gyro_rate->roll;
    g_control_sys.pid_pitch_rate.Actual = gyro_rate->pitch;
    g_control_sys.pid_yaw_rate.Actual = gyro_rate->yaw;

    // 计算 PID 输出
    *r_out = Rate_pid_update(&g_control_sys.pid_roll_rate, roll_rate_error, dt);
    *p_out = Rate_pid_update(&g_control_sys.pid_pitch_rate, pitch_rate_error, dt);
    *y_out = Rate_pid_update(&g_control_sys.pid_yaw_rate, yaw_rate_error, dt);
}

/*---------------将各个pid分别写成独立函数------------------*/


/**
 * @brief 遥控指令转换为目标角度(rc的L_Y_Value已经在函数内部进行处理，具体见g_control_sys.altitude_base_throttle数据)
 */
void control_attitude(RC_DataTypeDef *rc, attitude_t *target_attitude)
{
    int8_t sign;
    int16_t rc_value[4] = {0}; //  顺序:lx,ly,rx,ry
    float rc_value_float[4] = {0.00f};
    rc_value[0] = (rc->L_X_Value - 128); // z轴角
    rc_value[1] = (rc->L_Y_Value);       // 基准油门(0-1000)
    rc_value[2] = (rc->R_X_Value - 128); // x轴角
    rc_value[3] = (rc->R_Y_Value - 128); // y轴角

    for (uint8_t i = 0; i < 4; i++)
    {
        if (i == 1)
        {
            g_control_sys.altitude_base_throttle = 3.53 * rc_value[1];
            func_limit_ab(g_control_sys.altitude_base_throttle, 0.0f, 900.0f); //  如设1000则油门满转无法进行自稳pid调整
            g_control_sys.altitude_base_throttle = -g_control_sys.altitude_base_throttle + 900;
        }
        else
        {
            if (abs(rc_value[i]) < RC_DEADZONE)
                rc_value[i] = 0;
            else
            {
                if (rc_value[i] > 0)
                {
                    rc_value[i] = rc_value[i] - RC_DEADZONE;
                    sign = 1;
                }
                else if (rc_value[i] < 0)
                {
                    rc_value[i] = rc_value[i] + RC_DEADZONE;
                    sign = -1;
                }
            }
            func_limit_ab(rc_value[i], -126, 125);
            // 死区处理后摇杆数据为-126 ~ 125,将数据处理为-20° ~ +20°(符合y = (sign)*x?形式)
            rc_value_float[i] = sign * rc_value[i] * rc_value[i] * 0.00128;
            func_limit_ab(rc_value_float[i], -20.0f, 20.0f);
            // 将摇杆数据映射为角度(-20° ~ +20°)
        }
    }

    target_attitude->roll = rc_value_float[2];
    target_attitude->pitch = rc_value_float[3];
    target_attitude->yaw = rc_value_float[0];
    // printf("roll: %f, pitch: %f, yaw: %f, throttle, %f\n", target_attitude->roll, target_attitude->pitch, target_attitude->yaw, g_control_sys.altitude_base_throttle);
    // printf("%f,%f,%f,%f\n", target_attitude->roll, target_attitude->pitch, target_attitude->yaw, g_control_sys.altitude_base_throttle);
}

// 怠速状态
void motor_control_stop(void)
{
//    printf("SET-DUTY,3000,3000,0,0");
//    Bluetooth_Printf("SET-DUTY,3000,3000,0,0");

    pwm_set_duty(PWMA, 650);
    pwm_set_duty(PWMB, 650);
    pwm_set_duty(PWMC, 650);
    pwm_set_duty(PWMD, 650);
}

/**
 * @brief 电机混控（四轴 X 构型）
 *
 * 电机排列：
 *   1 (NW)     2 (NE)
 *       \     /
 *        \ M /
 *        / \ \
 *       /   \ \
 *   4 (SW)   3 (SE)
 *
 * 混控公式（根据日志）：
 * Motor_1 = T - roll + pitch + yaw
 * Motor_2 = T + roll - pitch + yaw
 * Motor_3 = T + roll + pitch - yaw
 * Motor_4 = T - roll - pitch - yaw
 */
void control_motor_mixer(float throttle, float roll_out, float pitch_out, float yaw_out, float height_out, motor_speed_t *motor_speed)
{
    if (!motor_speed)
        return;

//    float m1 = throttle + pitch_out + roll_out - yaw_out + height_out;
//    float m2 = throttle - pitch_out + roll_out + yaw_out + height_out;
//    float m3 = throttle - pitch_out - roll_out - yaw_out + height_out;
//    float m4 = throttle + pitch_out - roll_out + yaw_out + height_out;

//    float m1 = throttle + pitch_out + roll_out - yaw_out;
//    float m2 = throttle - pitch_out + roll_out + yaw_out; //
//    float m3 = throttle - pitch_out - roll_out - yaw_out; //
//    float m4 = throttle + pitch_out - roll_out + yaw_out; //

    float m1 = throttle - roll_out - pitch_out - yaw_out + height_out;// + roll_out;
    float m2 = throttle - roll_out + pitch_out + yaw_out + height_out; //
    float m3 = throttle + roll_out + pitch_out - yaw_out + height_out; //
    float m4 = throttle + roll_out - pitch_out + yaw_out + height_out; //


    // 限幅到 [0, 1000]

    motor_speed->motor1 = constrain_float_local(m1, 300, 850);
    motor_speed->motor2 = constrain_float_local(m2, 300, 850);
    motor_speed->motor3 = constrain_float_local(m3, 300, 850);
    motor_speed->motor4 = constrain_float_local(m4, 300, 850);
}

//校准偏移值
motor_pwm_t motor_pwm_offset = {
    .motor1_pwm = 0,//68-63
    .motor2_pwm = 0,//69-64
    .motor3_pwm = 0,//67-63
    .motor4_pwm = 0 //67-63
};


// 将油门值转化为PWM值
void motor_to_pwm(motor_speed_t motor_speed, motor_pwm_t *motor_pwm)
{
    if (!motor_pwm)
        return;
//    motor_pwm->motor1_pwm = (MOTOR_PWM_MAX - MOTOR_PWM_IDLE) * (motor_speed.motor1) / 1000.00 + MOTOR_PWM_IDLE;
//    motor_pwm->motor2_pwm = (MOTOR_PWM_MAX - MOTOR_PWM_IDLE) * (motor_speed.motor2) / 1000.00 + MOTOR_PWM_IDLE;
//    motor_pwm->motor3_pwm = (MOTOR_PWM_MAX - MOTOR_PWM_IDLE) * (motor_speed.motor3) / 1000.00 + MOTOR_PWM_IDLE;
//    motor_pwm->motor4_pwm = (MOTOR_PWM_MAX - MOTOR_PWM_IDLE) * (motor_speed.motor4) / 1000.00 + MOTOR_PWM_IDLE;


    //计算pwm（赋值时会进行类型转换）
    motor_pwm->motor1_pwm = (motor_speed.motor1) / 2 + MOTOR_PWM_MIN + motor_pwm_offset.motor1_pwm;
    motor_pwm->motor2_pwm = (motor_speed.motor2) / 2 + MOTOR_PWM_MIN + motor_pwm_offset.motor2_pwm;
    motor_pwm->motor3_pwm = (motor_speed.motor3) / 2 + MOTOR_PWM_MIN + motor_pwm_offset.motor3_pwm;
    motor_pwm->motor4_pwm = (motor_speed.motor4) / 2 + MOTOR_PWM_MIN + motor_pwm_offset.motor4_pwm;

    //限幅
    motor_pwm->motor1_pwm = constrain_int16_local(motor_pwm->motor1_pwm, MOTOR_PWM_MIN, MOTOR_PWM_MAX);
    motor_pwm->motor2_pwm = constrain_int16_local(motor_pwm->motor2_pwm, MOTOR_PWM_MIN, MOTOR_PWM_MAX);
    motor_pwm->motor3_pwm = constrain_int16_local(motor_pwm->motor3_pwm, MOTOR_PWM_MIN, MOTOR_PWM_MAX);
    motor_pwm->motor4_pwm = constrain_int16_local(motor_pwm->motor4_pwm, MOTOR_PWM_MIN, MOTOR_PWM_MAX);
}



void motor_control_pwm(motor_speed_t motor_speed)
{
//    motor_to_pwm(motor_speed, &motor_pwm);
//    printf("SET-DUTY,%d,%d",(int16)(motor_speed.motor1 * 10.0f), (int16)(motor_speed.motor2 * 10.0f));
//    Bluetooth_Printf("SET-DUTY,%d,%d",(int16)(motor_speed.motor3 * 10.0f), (int16)(motor_speed.motor4 * 10.0f));
    small_driver_set_duty_l((int16)(motor_speed.motor3 * 10.0f), (int16)(motor_speed.motor4 * 10.0f));
    small_driver_set_duty_r((int16)(motor_speed.motor1 * 10.0f), (int16)(motor_speed.motor2 * 10.0f));

//    pwm_set_duty(PWMA, motor_pwm.motor1_pwm);
//    pwm_set_duty(PWMB, motor_pwm.motor2_pwm);
//    pwm_set_duty(PWMC, motor_pwm.motor3_pwm);
//    pwm_set_duty(PWMD, motor_pwm.motor4_pwm);

}

float Test_Tar[2] = {0};

/**
 * @brief 处理串口接收到的调参命令
 * @param cmd 命令字符串
 * @return 1:成功 0:失败
 */
int handle_tuning_command(char* cmd, control_system_t* control)
{
    float value = 0;
    float value1 = 0;

    switch(cmd[0])
    {
        case 'P':
            if(cmd[2] == 'P')
            {
                if(parse_parameter_format(cmd, "P_Pitch_Rate", &value))
                {
                    control->pid_pitch_rate.kp = value;
                }
                else if(parse_parameter_format(cmd, "P_Pitch_Angle", &value))
                {
                    control->pid_pitch_angle.kp = value;
                }
            }
            else if(cmd[2] == 'R')
            {
                if(parse_parameter_format(cmd, "P_Roll_Rate", &value))
                {
                    control->pid_roll_rate.kp = value;
                }
                else if(parse_parameter_format(cmd, "P_Roll_Angle", &value))
                {
                    control->pid_roll_angle.kp = value;
                }
            }
            break;

        case 'I':
            if(cmd[2] == 'P')
            {
                if(parse_parameter_format(cmd, "I_Pitch_Rate", &value))
                {
                    control->pid_pitch_rate.ki = value;
                }
                else if(parse_parameter_format(cmd, "I_Pitch_Angle", &value))
                {
                    control->pid_pitch_angle.ki = value;
                }
            }
            else if(cmd[2] == 'R')
            {
                if(parse_parameter_format(cmd, "I_Roll_Rate", &value))
                {
                    control->pid_roll_rate.ki = value;
                }
                else if(parse_parameter_format(cmd, "I_Roll_Angle", &value))
                {
                    control->pid_roll_angle.ki = value;
                }
            }
            break;

        case 'D':
            if(cmd[2] == 'P')
            {
                if(parse_parameter_format(cmd, "D_Pitch_Rate", &value))
                {
                    control->pid_pitch_rate.kd = value;
                }
                else if(parse_parameter_format(cmd, "D_Pitch_Angle", &value))
                {
                    control->pid_pitch_angle.kd = value;
                }
            }
            else if(cmd[2] == 'R')
            {
                if(parse_parameter_format(cmd, "D_Roll_Rate", &value))
                {
                    control->pid_roll_rate.kd = value;
                }
                else if(parse_parameter_format(cmd, "D_Roll_Angle", &value))
                {
                    control->pid_roll_angle.kd = value;
                }
            }
            break;

        case 'n':
            if(parse_double_para_format(cmd, "name", &value, &value1))
            {
                Test_Tar[0] = value;
                Test_Tar[1] = value1;

                if( func_abs(Test_Tar[0]) <= 1000.0f && func_abs(Test_Tar[1]) <= 1000.0f )
                {
                    Test_Tar[0] = Test_Tar[0] * 0.01;
                    Test_Tar[1] = Test_Tar[1] * 0.01;
                }
                else
                {
                    Test_Tar[0] = 0;
                    Test_Tar[1] = 0;
                }

                target_attitude.pitch = Test_Tar[0];
                target_attitude.roll  = Test_Tar[1];

            }
            break;

        case 'S':
            if(parse_parameter_format(cmd, "S", &value))
            {
                base_throttle = value;
            }
            break;

        default:
            Bluetooth_Printf("Not PID Mode.\n");
            return 0;

    }
    return 1;
}
