#ifndef __APP_SYSTEM_H__
#define __APP_SYSTEM_H__

#include "zf_common_headfile.h"
#include "common_types.h"
#include "mw_attitude.h"
//#include "mw_control.h"

//单位：ms
#define  CCU60_CH0_CYCLE   2

// 系统全局状态
typedef struct
{
    sys_state_t state; // 系统状态

    // 系统时间(可用tick - last_tick简易定时)
    uint32_t tick;           // 系统时钟 (ms)
    uint32_t last_tick;      // 上一时刻系统时钟(用于处理system_getval()返回值中uint32的溢出问题)
    uint32_t buzzer_last_tick;
    uint32_t nrf24l01_last_tick;

    uint8_t  estop_latched;      // 0x05(0x01)软件急停锁存标志(仅0x05(0x00)可解除)
    uint8_t  tilt_fault;         // 倾角超限故障标志
    uint8_t  imu_fault;          // IMU初始化或传感器异常标志
    uint8_t  last_cmd_seq;       // 最近一次接收处理的可靠帧序号(诊断字段)
} system_status_t;

// 全局系统状态变量
extern system_status_t g_sys_status;
extern attitude_t target_attitude;
extern uint8_t throttle_Flag;
extern uint8_t check_Flag;

// 系统初始化
void system_init(void);

// 系统状态机更新(main内部的while循环中调用)
void system_update(void);

// 系统运行状态转换
void system_set_state(sys_state_t new_state);

// 系统获取当前状态
sys_state_t system_get_state(void);

void control_flag_state(void);

#endif
