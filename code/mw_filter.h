/*
 * mw_filter.h
 *
 *  Created on: 2026年1月21日
 *      Author: Jiang
 */

#ifndef CODE_MW_FILTER_H_
#define CODE_MW_FILTER_H_

#include "zf_common_headfile.h"

struct ekf_filter
{
    float LastP;
    float Now_P;
    float out;
    float Kg;
    float Q;
    float R;
};

// 定义二阶滤波器的结构体，保留历史状态
typedef struct {
    float x1, x2; // 输入的历史值 x[n-1], x[n-2]
    float y1, y2; // 输出的历史值 y[n-1], y[n-2]
} Butterworth_Struct;

float kalman_acc_x(float input);
float kalman_acc_y(float input);  //一维卡尔曼
float kalman_acc_z(float input);
float kalman_gyro_x(float input);
float kalman_gyro_y(float input);
float kalman_gyro_z(float input);
void Lowpass_filter(float *input, float alpha);
float Butterworth_Update(Butterworth_Struct *filter, float input_gyro);


#endif /* CODE_MW_FILTER_H_ */
