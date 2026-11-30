#ifndef __APP_CONFIG_H__
#define __APP_CONFIG_H__

// ==================== 系统配置 ====================

// 硬件版本
#define HARDWARE_VERSION "TC264D v1.0"

// 软件版本
#define SOFTWARE_VERSION "FlightControl v0.9"


// ==================== 控制配置 ====================

// // PID参数（需要根据实际调试调整）
// // 角度换
// #define PID_ROLL_KP (0.0f)
// #define PID_ROLL_KI (0.00f)
// #define PID_ROLL_KD (0.0f)

// #define PID_PITCH_KP (0.0f)
// #define PID_PITCH_KI (0.00f)
// #define PID_PITCH_KD (0.0f)

// #define PID_YAW_KP (0.0f)
// #define PID_YAW_KI (0.00f)
// #define PID_YAW_KD (0.0f)

// // 四元数环
// #define PID_Q1_KP (0.0f)
// #define PID_Q1_KI (0.00f)
// #define PID_Q1_KD (0.0f)

// #define PID_Q2_KP (0.0f)
// #define PID_Q2_KI (0.00f)
// #define PID_Q2_KD (0.0f)

// #define PID_Q3_KP (0.0f)
// #define PID_Q3_KI (0.00f)
// #define PID_Q3_KD (0.0f)

// // 角速度环
// #define PID_ROLL_RATE_KP (0.0f)
// #define PID_ROLL_RATE_KI (0.00f)
// #define PID_ROLL_RATE_KD (0.0f)

// #define PID_PITCH_RATE_KP (0.0f)
// #define PID_PITCH_RATE_KI (0.00f)
// #define PID_PITCH_RATE_KD (0.0f)

// #define PID_YAW_RATE_KP (0.0f)
// #define PID_YAW_RATE_KI (0.00f)
// #define PID_YAW_RATE_KD (0.0f)

// // 高度环(在正式调定点悬浮时再给pid值)
// #define PID_ALTITUDE_KP (0.0f)
// #define PID_ALTITUDE_KI (0.00f)
// #define PID_ALTITUDE_KD (0.0f)

//  ==================== 控制配置 ====================

#define P_CONTROL_CIRCLE // 1:四元数环使用
// ==================== 调试配置 ====================
#define DEBUG_ENABLE (1)
#define DEBUG_VERBOSE (1)

// ==================== 通信协议配置 (comm_hub V1.1) ====================
// 1: 启用 0xAA 0x55 二进制通信协议; 0: 退回旧版独立调试模式
#ifndef PROTOCOL_ENABLE
#define PROTOCOL_ENABLE                 (1)
#endif

// 协议物理串口选择（可在 UART_0 / UART_1 / UART_2 间切换）
#define PROTOCOL_UART_PORT_0            (0)
#define PROTOCOL_UART_PORT_1            (1)
#define PROTOCOL_UART_PORT_2            (2)
#ifndef PROTOCOL_UART_PORT
#define PROTOCOL_UART_PORT              (PROTOCOL_UART_PORT_0)
#endif
#define PROTOCOL_UART_BAUDRATE          (921600)

// 1: 保留旧版 small_driver 7B(0xA5 0x01)及 PWM650 输出; 0: 停用旧电调直发，统一走 0x12->网关->0x20
#ifndef FC_LEGACY_SMALL_DRIVER_EN
#define FC_LEGACY_SMALL_DRIVER_EN       (0)
#endif

#if (PROTOCOL_ENABLE && (PROTOCOL_UART_PORT == PROTOCOL_UART_PORT_0))
#define PROTOCOL_UART0_BINARY_EN        (1)
#else
#define PROTOCOL_UART0_BINARY_EN        (0)
#endif

#endif
