#include "mw_filter.h"

//以下为简单一阶卡尔曼滤波
//鄙人目前调卡尔曼参数经验较少
//以下参数为鄙人不断对比后得出的参数，目前仍需精进
static struct ekf_filter ekf_acc_x = {
    .LastP = 0.02f,     //先验估计（经过迭代后，LastP逐渐减小，收敛到稳态值）
    .Now_P = 0.0f,
    .out   = 0.0f,
    .Kg    = 0.0f,
    .Q     = 0.001f,    //过程噪声的协方差(Q增大更信任测量值)
    .R     = 0.4f       //测量噪声的协方差(R增大更信任预测值，更平滑，响应更稍慢)
};

float kalman_acc_x(float input)  //一维卡尔曼
{
    ekf_acc_x.Now_P = ekf_acc_x.LastP + ekf_acc_x.Q;
    ekf_acc_x.Kg = ekf_acc_x.Now_P / (ekf_acc_x.Now_P + ekf_acc_x.R);
    ekf_acc_x.out = ekf_acc_x.out + ekf_acc_x.Kg * (input - ekf_acc_x.out);
    ekf_acc_x.LastP = (1-ekf_acc_x.Kg) * ekf_acc_x.Now_P ;

    return ekf_acc_x.out;
}

static struct ekf_filter ekf_acc_y = {
    .LastP = 0.02f,
    .Now_P = 0.0f,
    .out   = 0.0f,
    .Kg    = 0.0f,
    .Q     = 0.001f,
    .R     = 0.4f
};

float kalman_acc_y(float input)  //一维卡尔曼
{
    ekf_acc_y.Now_P = ekf_acc_y.LastP + ekf_acc_y.Q;
    ekf_acc_y.Kg = ekf_acc_y.Now_P / (ekf_acc_y.Now_P + ekf_acc_y.R);
    ekf_acc_y.out = ekf_acc_y.out + ekf_acc_y.Kg * (input - ekf_acc_y.out);
    ekf_acc_y.LastP = (1-ekf_acc_y.Kg) * ekf_acc_y.Now_P ;

    return ekf_acc_y.out;
}

static struct ekf_filter ekf_acc_z = {
    .LastP = 0.02f,
    .Now_P = 0.0f,
    .out   = 0.0f,
    .Kg    = 0.0f,
    .Q     = 0.001f,
    .R     = 0.4f
};

float kalman_acc_z(float input)  //一维卡尔曼
{
    ekf_acc_z.Now_P = ekf_acc_z.LastP + ekf_acc_z.Q;
    ekf_acc_z.Kg = ekf_acc_z.Now_P / (ekf_acc_z.Now_P + ekf_acc_z.R);
    ekf_acc_z.out = ekf_acc_z.out + ekf_acc_z.Kg * (input - ekf_acc_z.out);
    ekf_acc_z.LastP = (1-ekf_acc_z.Kg) * ekf_acc_z.Now_P ;

    return ekf_acc_z.out;
}

void Lowpass_filter(float *input, float alpha)
{
    static float prev_output = 0.0f;

    *input = alpha * (*input) + (1.0f - alpha) * prev_output;

    prev_output = *input;  // 保存当前输出
}

static struct ekf_filter ekf_gyro_x = {
    .LastP = 0.02f,
    .Now_P = 0.0f,
    .out   = 0.0f,
    .Kg    = 0.0f,
    .Q     = 0.001f,
    .R     = 0.4f
};

float kalman_gyro_x(float input)  //一维卡尔曼
{
    ekf_gyro_x.Now_P = ekf_gyro_x.LastP + ekf_gyro_x.Q;
    ekf_gyro_x.Kg = ekf_gyro_x.Now_P / (ekf_gyro_x.Now_P + ekf_gyro_x.R);
    ekf_gyro_x.out = ekf_gyro_x.out + ekf_gyro_x.Kg * (input - ekf_gyro_x.out);
    ekf_gyro_x.LastP = (1-ekf_gyro_x.Kg) * ekf_gyro_x.Now_P ;

    return ekf_gyro_x.out;
}

static struct ekf_filter ekf_gyro_y = {
    .LastP = 0.02f,
    .Now_P = 0.0f,
    .out   = 0.0f,
    .Kg    = 0.0f,
    .Q     = 0.001f,
    .R     = 0.4f
};

float kalman_gyro_y(float input)  //一维卡尔曼
{
    ekf_gyro_y.Now_P = ekf_gyro_y.LastP + ekf_gyro_y.Q;
    ekf_gyro_y.Kg = ekf_gyro_y.Now_P / (ekf_gyro_y.Now_P + ekf_gyro_y.R);
    ekf_gyro_y.out = ekf_gyro_y.out + ekf_gyro_y.Kg * (input - ekf_gyro_y.out);
    ekf_gyro_y.LastP = (1-ekf_gyro_y.Kg) * ekf_gyro_y.Now_P ;

    return ekf_gyro_y.out;
}

static struct ekf_filter ekf_gyro_z = {
    .LastP = 0.02f,
    .Now_P = 0.0f,
    .out   = 0.0f,
    .Kg    = 0.0f,
    .Q     = 0.001f,
    .R     = 0.4f
};

float kalman_gyro_z(float input)  //一维卡尔曼
{
    ekf_gyro_z.Now_P = ekf_gyro_z.LastP + ekf_gyro_z.Q;
    ekf_gyro_z.Kg = ekf_gyro_z.Now_P / (ekf_gyro_z.Now_P + ekf_gyro_z.R);
    ekf_gyro_z.out = ekf_gyro_z.out + ekf_gyro_z.Kg * (input - ekf_gyro_z.out);
    ekf_gyro_z.LastP = (1-ekf_gyro_z.Kg) * ekf_gyro_z.Now_P ;

    return ekf_gyro_z.out;
}



// 采样率 fs = 500Hz, 截止频率 fc = 40Hz 时的系数值 (通过 MATLAB 或 Python 计算得出)
const float b0 = 0.04613197f;
const float b1 = 0.09226394f;
const float b2 = 0.04613197f;
const float a1 = -1.30728503f;
const float a2 = 0.49181291f;

// 滤波执行函数 (放在你的 2ms 定时器中断里，读取完原始角速度后调用)
float Butterworth_Update(Butterworth_Struct *filter, float input_gyro)
{
    float output;

    // 核心差分方程
    output = b0 * input_gyro + b1 * filter->x1 + b2 * filter->x2
             - a1 * filter->y1 - a2 * filter->y2;

    // 更新历史状态，为下一次 2ms 周期做准备
    filter->x2 = filter->x1;
    filter->x1 = input_gyro;
    filter->y2 = filter->y1;
    filter->y1 = output;

    return output;
}



