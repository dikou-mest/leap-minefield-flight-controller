#include "hal_interrupt.h"

sensor_imu_t imu;

attitude_t target_attitude = {0, 0, 0};      //目标角度
attitude_t currnet_attitude;           //当前角度

attitude_t target_rate = {0};     //目标角速度
attitude_t gyro_rate;       //当前角速度

float roll_out, pitch_out, yaw_out; //欧拉角姿态输出
float height_out = 0;

uint16_t altitude, altitude_target; //高度参数

float base_throttle = 0;                //高度环基础油门

Tof_DataTypeDef tofdata;            //亚博TOF数据
lidar  Lidar;                       //北醒Luna距离数据
Tof_t  Tof;                         //逐飞TOF数据

Flow_t flow;

uint8_t PID_Flag = 0;


//2ms执行一次
void CC60_Pit_Ch0_Callback(void)
{
    /*----------姿态检测，pid控制----------*/
    static uint32_t PID_Cnt = 0;
    PID_Cnt++;

    IMU_Data_Get(&imu, &gyro_rate);
    if(PID_Cnt % 3 == 0)
    {
        attitude_update_quat_yaw_integrate_optimized(&imu, 0.006);
        attitude_get_euler(&currnet_attitude);
    }
    if(PID_Cnt % 10 == 0)
    {
        dl1b_GetData(&Tof);

        key_scanner();
    }
    if(PID_Cnt % 12 == 0)
    {
        Flow_Duty(&flow, 0.024);
    }

    if(KEY_LONG_PRESS == key_get_state(KEY_1))
    {
        key_clear_state(KEY_1);
        if(throttle_Flag == 0 &&
           g_sys_status.estop_latched == 0 &&
           g_sys_status.imu_fault == 0 &&
           g_sys_status.tilt_fault == 0 &&
           g_sys_status.state != SYS_STATE_ERROR)
        {
            PID_Flag = 1;
        }
    }
    else if(KEY_LONG_PRESS == key_get_state(KEY_2))
    {
        key_clear_state(KEY_2);

        if(PID_Flag == 1 &&
           throttle_Flag == 0 &&
           g_sys_status.estop_latched == 0 &&
           g_sys_status.imu_fault == 0 &&
           g_sys_status.tilt_fault == 0 &&
           g_sys_status.state != SYS_STATE_ERROR)
        {
            throttle_Flag = 1;
        }
    }

    if(g_sys_status.estop_latched || g_sys_status.imu_fault ||
       g_sys_status.tilt_fault || g_sys_status.state == SYS_STATE_ERROR)
    {
        PID_Flag = 0;
        throttle_Flag = 0;
        base_throttle = 0;
    }

    control_flag_state();

    if(PID_Cnt % 20 == 0)
    {
        if(throttle_Flag >= 3)
        {
            height_out = control_update_Height_loop(&Tof, 0.02);
        }
    }

    if(PID_Cnt % 12 == 0)
    {
        if(throttle_Flag == 5)
        {
//            Bluetooth_Printf("%.2f, %.2f\n", target_x, target_y);

            control_update_flow_loop(&flow, &target_attitude, 0.024);
        }
    }

    if(PID_Cnt % 3 == 0)
    {
        control_update_angle_loop(&target_attitude, &currnet_attitude, &target_rate, 0.006);
    }

    control_update_rate_loop(&target_rate, &gyro_rate, &roll_out, &pitch_out, &yaw_out, 0.002);

    if(PID_Flag &&
       g_sys_status.estop_latched == 0 &&
       g_sys_status.imu_fault == 0 &&
       g_sys_status.tilt_fault == 0 &&
       g_sys_status.state != SYS_STATE_ERROR)
    {
        control_motor_mixer(base_throttle, roll_out, pitch_out, yaw_out, height_out, &motor_speed);
        motor_control_pwm(motor_speed);
    }
    else
    {
        motor_control_stop();
        all_pid_reset();
        PID_Flag = 0;
        throttle_Flag = 0;
        base_throttle = 0;
    }

}

//static uint8_t Tof_data;
static uint8_t LC307_data;

void UART3_Rx_Callback(void)
{
//    uart_query_byte(UART_3, &Tof_data);

    uart_query_byte(UART_3, &LC307_data);

    Flow_Get(LC307_data);

//    gpio_set_level(P20_3, 0);

//    Luna_Data(Tof_data);
//    Processing_Data(Tof_data);
}


void UART1_Rx_Callback(void)
{
    uart_callback();
}

