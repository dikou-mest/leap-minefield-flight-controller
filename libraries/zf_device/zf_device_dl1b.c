/*********************************************************************************************************************
* TC264 Opensourec Library 即（TC264 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 TC264 开源库的一部分
*
* TC264 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          zf_device_dl1b
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          ADS v1.10.2
* 适用平台          TC264D
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2022-09-15       pudding           first version
********************************************************************************************************************/
/*********************************************************************************************************************
* 接线定义：
*                   ------------------------------------
*                   模块管脚            单片机管脚
*                   SCL                 查看 zf_device_dl1b.h 中 DL1B_SCL_PIN  宏定义
*                   SDA                 查看 zf_device_dl1b.h 中 DL1B_SDA_PIN  宏定义
*                   XS                  查看 zf_device_dl1b.h 中 DL1B_XS_PIN  宏定义
*                   VCC                 5V 电源
*                   GND                 电源地
*                   ------------------------------------
********************************************************************************************************************/

#include "zf_common_debug.h"

#include "zf_driver_delay.h"
#include "zf_driver_exti.h"
#include "zf_driver_soft_iic.h"

#include "zf_device_dl1b.h"
#include "zf_device_config.h"
#include "zf_device_type.h"

uint8 dl1b_init_flag = 0;
uint8 dl1b_finsh_flag = 0;
uint16 dl1b_distance_mm = 8192;

#if DL1B_USE_SOFT_IIC
static soft_iic_info_struct dl1b_iic_struct;

#define dl1b_transfer_8bit_array(tdata, tlen, rdata, rlen)      (soft_iic_transfer_8bit_array(&dl1b_iic_struct, (tdata), (tlen), (rdata), (rlen)))
#else
#error "暂不支持硬件IIC通讯"
#endif

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     返回以毫米为单位的范围读数
// 参数说明     void
// 返回参数     void
// 使用示例     dl1b_get_distance();
// 备注信息     在开始单次射程测量后也调用此函数
//-------------------------------------------------------------------------------------------------------------------
void dl1b_get_distance (void)
{
    if(dl1b_init_flag)
    {
        uint8 data_buffer[3] = {0};
        int16 dl1b_distance_temp = 0;

        data_buffer[0] = DL1B_GPIO__TIO_HV_STATUS >> 8;
        data_buffer[1] = DL1B_GPIO__TIO_HV_STATUS & 0xFF;
        dl1b_transfer_8bit_array(data_buffer, 2, &data_buffer[2], 1);

        if(data_buffer[2])
        {

            data_buffer[0] = DL1B_SYSTEM__INTERRUPT_CLEAR >> 8;
            data_buffer[1] = DL1B_SYSTEM__INTERRUPT_CLEAR & 0xFF;
            data_buffer[2] = 0x01;
            dl1b_transfer_8bit_array(data_buffer, 3, data_buffer, 0);// clear Interrupt

            data_buffer[0] = DL1B_RESULT__RANGE_STATUS >> 8;
            data_buffer[1] = DL1B_RESULT__RANGE_STATUS & 0xFF;
            dl1b_transfer_8bit_array(data_buffer, 2, &data_buffer[2], 1);

            if(0x89 == data_buffer[2])
            {
                data_buffer[0] = DL1B_RESULT__FINAL_CROSSTALK_CORRECTED_RANGE_MM_SD0 >> 8;
                data_buffer[1] = DL1B_RESULT__FINAL_CROSSTALK_CORRECTED_RANGE_MM_SD0 & 0xFF;
                dl1b_transfer_8bit_array(data_buffer, 2, data_buffer, 2);
                dl1b_distance_temp = data_buffer[0];
                dl1b_distance_temp = (dl1b_distance_temp << 8) | data_buffer[1];

                if(dl1b_distance_temp > 4000 || dl1b_distance_temp < 0)
                {
                    dl1b_distance_mm = 8192;
                    dl1b_finsh_flag = 0;
                }
                else
                {
                    dl1b_distance_mm = dl1b_distance_temp;
                    dl1b_finsh_flag = 1;
                }
            }
            else
            {
                dl1b_distance_mm = 8192;
                dl1b_finsh_flag = 0;
            }
        }
        else
        {
            dl1b_distance_mm = 8192;
            dl1b_finsh_flag = 0;
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     DL1B INT 中断响应处理函数
// 参数说明     void
// 返回参数     void
// 使用示例     dl1b_int_handler();
// 备注信息     本函数需要在 DL1B_INT_PIN 对应的外部中断处理函数中调用
//-------------------------------------------------------------------------------------------------------------------
void dl1b_int_handler (void)
{
#if DL1B_INT_ENABLE
    dl1b_get_distance();
#endif
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     初始化 DL1B
// 参数说明     void
// 返回参数     uint8           1-初始化失败 0-初始化成功
// 使用示例     dl1b_init();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
uint8 dl1b_init (void)
{
    uint8   return_state    = 0;
    uint8   data_buffer[2 + sizeof(dl1b_config_file)];
    uint16  time_out_count  = 0;

#if DL1B_USE_SOFT_IIC
    soft_iic_init(&dl1b_iic_struct, DL1B_DEV_ADDR, DL1B_SOFT_IIC_DELAY, DL1B_SCL_PIN, DL1B_SDA_PIN);
#else
    iic_init(DL1B_IIC, DL1B_DEV_ADDR, DL1B_IIC_SPEED, DL1B_SCL_PIN, DL1B_SDA_PIN);
#endif
    gpio_init(DL1B_XS_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);

    do
    {
        system_delay_ms(50);
        gpio_low(DL1B_XS_PIN);
        system_delay_ms(10);
        gpio_high(DL1B_XS_PIN);
        system_delay_ms(50);

        data_buffer[0] = DL1B_FIRMWARE__SYSTEM_STATUS >> 8;
        data_buffer[1] = DL1B_FIRMWARE__SYSTEM_STATUS & 0xFF;
        dl1b_transfer_8bit_array(data_buffer, 2, &data_buffer[2], 1);
        return_state = (0x01 == (data_buffer[2] & 0x01)) ? (0) : (1);
        if(1 == return_state)
        {
            break;
        }

        data_buffer[0] = DL1B_I2C_SLAVE__DEVICE_ADDRESS >> 8;
        data_buffer[1] = DL1B_I2C_SLAVE__DEVICE_ADDRESS & 0xFF;
        memcpy(&data_buffer[2], (uint8 *)dl1b_config_file, sizeof(dl1b_config_file));
        dl1b_transfer_8bit_array(data_buffer, 2 + sizeof(dl1b_config_file), data_buffer, 0);

        while(1)
        {
            data_buffer[0] = DL1B_GPIO__TIO_HV_STATUS >> 8;
            data_buffer[1] = DL1B_GPIO__TIO_HV_STATUS & 0xFF;
            dl1b_transfer_8bit_array(data_buffer, 2, &data_buffer[2], 1);
            if(0x00 == (data_buffer[2] & 0x01))
            {
                time_out_count = 0;
                break;
            }
            if(DL1B_TIMEOUT_COUNT < time_out_count ++)
            {
                return_state = 1;
                break;
            }
            system_delay_ms(1);
        }

        dl1b_init_flag = 1;
    }while(0);

#if DL1B_INT_ENABLE
    exti_init(DL1B_INT_PIN, EXTI_TRIGGER_FALLING);
    dl1b_int_handler();
    dl1b_finsh_flag = 0;
#endif
    set_tof_type(TOF_DL1B, dl1b_int_handler);

    return return_state;
}


#define TOF_LPF_ALPHA             0.25f // 滤波系数
#define TOF_MAX_VALID_DIST        1400 // 数据上限 (mm)
#define TOF_MUTATION_THRESHOLD    300 // 突变判定阈值 (mm)
#define TOF_ERROR_CODE            8192 // 逐飞库默认错误码
#define TOF_TRUST_MAX_COUNT       5 // 信任计数器阈值（连续5次突变则信任新数据）


void dl1b_GetData(Tof_t *Tof)
{
    static uint8_t trust_cnt = 0;
    static uint8_t err_cnt = 0;      // 新增：错误码连续计数器

    dl1b_get_distance();
    Tof->Dist = dl1b_distance_mm;

    // 1. 处理 8192 错误码 (核心修复部分)
    if (Tof->Dist == TOF_ERROR_CODE)
    {
        err_cnt++;
        // 如果连续报错，说明无人机已超出量程
        if (err_cnt >= TOF_TRUST_MAX_COUNT)
        {
            // 强制告诉高度环：现在高度已经达到了最大量程上限
            // 这样如果目标高度设定小于1400，PID就会自动收油门下降
            Tof->filter_Dist = TOF_MAX_VALID_DIST;
            err_cnt = TOF_TRUST_MAX_COUNT; // 防止溢出
        }
        return; // 直接退出，不参与低通滤波
    }
    else
    {
        err_cnt = 0; // 一旦读到有效数据，清零错误计数
    }

    // 2. 初始化防突变（开机第一次拿到有效数据时）
    if (Tof->filter_Dist == 0)
    {
        if (Tof->Dist > TOF_MAX_VALID_DIST)
        {
            Tof->filter_Dist = TOF_MAX_VALID_DIST;
        }
        else
        {
            Tof->filter_Dist = Tof->Dist;
        }
        return;
    }

    // 3. 计算当前值与上次滤波值的绝对差值
    uint16_t diff = (Tof->Dist > Tof->filter_Dist) ?
    (Tof->Dist - Tof->filter_Dist) :
    (Tof->filter_Dist - Tof->Dist);

    // 4. 判断是否大于 1400 或 发生突变
    if ((Tof->Dist > TOF_MAX_VALID_DIST) || (diff > TOF_MUTATION_THRESHOLD))
    {
        // 引入信任机制，防止死锁
        trust_cnt++;
        if (trust_cnt >= TOF_TRUST_MAX_COUNT)
        {
            // 连续多次突变，说明前方环境发生大跳变，强制采用新数据
            Tof->filter_Dist = (Tof->Dist > TOF_MAX_VALID_DIST) ? TOF_MAX_VALID_DIST : Tof->Dist;
            trust_cnt = 0;
        }
        // else: 次数不够，认为是瞬时干扰，丢弃本次数据，沿用上一次的值
    }
    else
    {
        // 5. 执行浮点一阶低通滤波
        trust_cnt = 0; // 数据恢复平滑，清零计数器
        Tof->filter_Dist = (uint16_t)( (float)Tof->Dist * TOF_LPF_ALPHA +
                                       (float)Tof->filter_Dist * (1.0f - TOF_LPF_ALPHA) );

    }
}




#define FILTER_WINDOW_SIZE  10       // 均值滤波窗口大小
#define TOF_ERROR_CODE      8192    // 逐飞库默认错误码

//滑动均值滤波
void Tof_GetData_MAF(Tof_t *Tof)
{
    // 静态变量，用于记录历史数据和状态
    static uint16_t dist_buffer[FILTER_WINDOW_SIZE] = {0};
    static uint8_t  buffer_index = 0;
    static uint8_t  buffer_fill_count = 0;
    static uint16_t last_valid_dist = 0;
    static uint8_t  has_valid_data = 0;

    // 1. 调用底层函数，刷新数据
    dl1b_get_distance();
    uint16_t current_dist = dl1b_distance_mm;

    // 2. 异常数据拦截（把 0 和 8192 统统挡在门外，不污染历史缓冲区）
    if (current_dist == 0 || current_dist == TOF_ERROR_CODE)
    {
        if (has_valid_data)
        {
            Tof->filter_Dist = last_valid_dist;  // 维持最后一次的平滑有效值
        }
        else
        {
            Tof->filter_Dist = 0;
        }
        return; // 直接退出，当前帧不参与均值计算
    }

    // 3. 当前数据有效，更新历史缓冲区
    dist_buffer[buffer_index] = current_dist;
    buffer_index = (buffer_index + 1) % FILTER_WINDOW_SIZE;

    if (buffer_fill_count < FILTER_WINDOW_SIZE)
    {
        buffer_fill_count++;
    }

    // 4. 计算均值（因为异常值已被拦截，这里直接闭眼求和即可）
    uint32_t sum = 0;
    for (uint8_t i = 0; i < buffer_fill_count; i++)
    {
        sum += dist_buffer[i];
    }

    // 5. 更新状态并输出
    uint16_t avg_dist = (uint16_t)(sum / buffer_fill_count);

    last_valid_dist = avg_dist;
    has_valid_data = 1;
    Tof->filter_Dist = avg_dist;
}
