#ifndef __HAL_INTERRUPT_H
#define __HAL_INTERRUPT_H

#include "zf_common_headfile.h"
#include "common_types.h"
#include "mw_control.h"

extern attitude_t target_attitude;
extern attitude_t currnet_attitude;
extern attitude_t target_rate;
extern uint8_t PID_Flag;
extern sensor_imu_t imu;
extern float base_throttle;
extern lidar Lidar;
extern float height_out;
extern Flow_t flow;
extern Tof_t  Tof;

void CC60_Pit_Ch0_Callback(void);
void UART3_Rx_Callback(void);
void UART1_Rx_Callback(void);

#endif
