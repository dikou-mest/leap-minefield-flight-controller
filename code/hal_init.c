#include "hal_init.h"

/*----------------------------------------------------------*/

// UART配置 (一共使用四个串口,串口0已经在debug_init中初始化(用于调试输出))
// UART1: P33.12 P33.13
// UART2: P10.5 P10.6
// UART3: P15.6 P15.7
//#define UART1_PRINTF_BAUD   115200
//#define UART1_DEBUG_NUM     UART_1
//#define UART1_TX_PIN_NUM    UART1_TX_P33_12
//#define UART1_RX_PIN_NUM    UART1_RX_P33_13

#define UART2_PRINTF_BAUD   115200
#define UART2_DEBUG_NUM     UART_2
#define UART2_TX_PIN_NUM    UART2_TX_P10_5
#define UART2_RX_PIN_NUM    UART2_RX_P10_6

#define UART3_PRINTF_BAUD   115200
#define UART3_DEBUG_NUM     UART_3
#define UART3_TX_PIN_NUM    UART3_TX_P15_6
#define UART3_RX_PIN_NUM    UART3_RX_P15_7
/*----------------------------------------------------------*/

// CAN配置 - 使用英飞凌库(具体见hal_can.h/.c)
// 需要在此处配置CAN的相关参数

/*----------------------------------------------------------*/
// PWM配置 - 使用逐飞库
// PWMA: P00.0 P00.1 P00.2 P00.3
// PWMB: P02.0 P02.1 P02.2 P02.3

// SPI配置 (一个软件SPI,两个硬件SPI)
// SPI2: P13.0 P13.1 P13.2 P13.3
// 软件SPI:
#define SPI_s_Delay 0

#define SPI_s_MODE SPI_MODE0

#define SPI_s_BAUD 1000000 // 1MHz波特率

#define SPI_s_CS_PIN_NUM P13_3
#define SPI_s_MISO_PIN_NUM P13_2
#define SPI_s_MOSI_PIN_NUM P13_1
#define SPI_s_SCLK_PIN_NUM P13_0

// 硬件SPI(SPI1--nrf24l01无线接收)(imu660的SPI于zf的imu660库中init中已经初始化)

#define SPI1_NUM SPI_1
#define SPI1_MODE SPI_MODE0
#define SPI1_BAUD 1000000
#define SPI1_SCLK_PIN_NUM SPI1_SCLK_P11_6
#define SPI1_MOSI_PIN_NUM SPI1_MOSI_P11_9
#define SPI1_MISO_PIN_NUM SPI1_MISO_P10_1
#define SPI1_CS_PIN_NUM SPI1_CS4_P11_11

/*----------------------------------------------------------*/
// 普通io口配置(按键，蜂鸣器)
#define KEY1 P33_4
#define KEY2 P33_5
#define KEY3 P33_6
#define KEY4 P33_7

/*----------------------------------------------------------*/

/**
 * @brief 初始化所有硬件外设
 */
void hal_init(void)
{
    // 关闭全局中断(创造类似于临界区确保初始化的完整)
    interrupt_global_disable();

    // 初始化各个外设
    hal_uart_init();
    hal_spi_init();
    hal_can_init();
    hal_pwm_init();
    hal_adc_init();
    hal_gpio_init();

    // 打开全局中断
    interrupt_global_enable(0);
}

/**
 * @brief 初始化UART外设
 */
void hal_uart_init(void)
{
    // UART1: 调试输出和系统日志
    uart_init(UART1_DEBUG_NUM, UART1_PRINTF_BAUD, UART1_TX_PIN_NUM, UART1_RX_PIN_NUM);

    // UART2: 蓝牙调试
//    bluetooth_ch9141_init();

    // UART3:
//    uart_init(UART3_DEBUG_NUM, UART3_PRINTF_BAUD, UART3_TX_PIN_NUM, UART3_RX_PIN_NUM);
//    uart_rx_interrupt(UART3_DEBUG_NUM, 1); // 使能接收中断
}

/**
 * @brief 初始化SPI外设
 */
void hal_spi_init(void)
{
    // 软件SPI配置:
    soft_spi_info_struct spi_obj =
        {
            .config.mode = SPI_s_MODE,
            .config.use_cs = 1,
            .config.use_miso = 1,
            .delay = SPI_s_Delay,
            .cs_pin = SPI_s_CS_PIN_NUM,
            .miso_pin = SPI_s_MISO_PIN_NUM,
        }; // 默认配置:使能CS,MISO,MODE_0,Delay为0
    soft_spi_init(&spi_obj, SPI_s_MODE, SPI_s_Delay,
                  SPI_s_SCLK_PIN_NUM, SPI_s_MOSI_PIN_NUM,
                  SPI_s_MISO_PIN_NUM, SPI_s_CS_PIN_NUM);

    // 硬件SPI配置(SPI1--nrf24l01无线接收):
    spi_init(SPI1_NUM, SPI1_MODE, SPI1_BAUD, SPI1_SCLK_PIN_NUM,
             SPI1_MOSI_PIN_NUM, SPI1_MISO_PIN_NUM, SPI1_CS_PIN_NUM);

}

/**
 * @brief 初始化CAN外设
 */
void hal_can_init(void)
{
    // CAN: 使用英飞凌iLLD库配置
    // 需要根据硬件原理图和iLLD文档配置CAN接口
    // 例如: P20.7 TX, P20.8 RX

    // 这里可以调用英飞凌官方库的初始化函数
    // can_init(CAN1, 500000);  // 500k波特率示例
}

/**
 * @brief 初始化PWM外设
 */
void hal_pwm_init(void)
{

    // PWMA通道初始化 - 用于四轴电机驱动
    pwm_init(PWMA, PWM_FREQ, PWM_DUTY_INIT); // P00.0 - Motor A0
    pwm_init(PWMB, PWM_FREQ, PWM_DUTY_INIT); // P00.1 - Motor A1
    pwm_init(PWMC, PWM_FREQ, PWM_DUTY_INIT); // P00.2 - Motor A2
    pwm_init(PWMD, PWM_FREQ, PWM_DUTY_INIT); // P00.3 - Motor A3
}

/**
 * @brief 初始化ADC外设(目前用不上)
 */
void hal_adc_init(void)
{
    // ADC: 模拟输入通道
    // 例如: 电池电压检测
}

/**
 * @brief 初始化GPIO外设
 */
void hal_gpio_init(void)
{
    // 按键输入
    key_init(10); // 具体见zf_key.h

    gpio_init(BEEP, GPO, 1, GPO_PUSH_PULL); // 蜂鸣器初始化
//    gpio_init(P02_5, GPO, 0, GPO_PUSH_PULL);
    gpio_init(P15_2, GPO, 1, GPO_PUSH_PULL);
    gpio_init(P21_4, GPO, 0, GPO_PUSH_PULL);
    gpio_init(P21_6, GPO, 0, GPO_PUSH_PULL);
    gpio_init(P21_7, GPO, 1, GPO_PUSH_PULL);
    gpio_init(P20_3, GPO, 1, GPO_PUSH_PULL);
}
