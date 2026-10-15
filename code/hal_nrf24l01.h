/*********************************************************************************************************************
 * @file        hal_nrf24l01.h
 * @brief       NRF24L01 无线模块驱动头文件
 * @version     v1.0
 * @date        2026-01-08
 ********************************************************************************************************************/

#ifndef __HAL_NRF24L01_H__
#define __HAL_NRF24L01_H__

#include "zf_common_headfile.h"

// =================================================================================
// NRF24L01 引脚定义
// =================================================================================
#define NRF_SPI_NUM SPI_1 // 使用 SPI1
// CE 和 IRQ 引脚建议选择空闲的 GPIO
#define NRF_CE_PIN P11_12 // 默认使用 P11.12 作为 CE
#define NRF_IRQ_PIN P11_3 // 默认使用 P11.3 作为 IRQ

// =================================================================================
// NRF24L01 命令和寄存器定义
// =================================================================================
#define NRF24L01_TEST_ADDR "nRF24"

#define NRF_REG_CONFIG 0x00
#define NRF_REG_EN_AA 0x01
#define NRF_REG_EN_RXADDR 0x02
#define NRF_REG_SETUP_AW 0x03
#define NRF_REG_SETUP_RETR 0x04
#define NRF_REG_RF_CH 0x05
#define NRF_REG_RF_SETUP 0x06
#define NRF_REG_STATUS 0x07
#define NRF_REG_TX_ADDR 0x10
#define NRF_REG_RX_ADDR_P0 0x0A
#define NRF_REG_RX_PW_P0 0x11

// NRF24L01指令
#define NRF_CMD_READ_REG 0x00
#define NRF_CMD_WRITE_REG 0x20
#define NRF_CMD_RD_RX_PLOAD 0x61
#define NRF_CMD_WR_TX_PLOAD 0xA0
#define NRF_CMD_FLUSH_TX 0xE1
#define NRF_CMD_FLUSH_RX 0xE2
#define NRF_CMD_NOP 0xFF

#define TX_ADR_WIDTH 5    // 地址宽度 5字节
#define RX_PLOAD_WIDTH 16 // 数据载荷长度 16字节
#define NRF_CE_LOW() gpio_low(NRF_CE_PIN)
#define NRF_CE_HIGH() gpio_high(NRF_CE_PIN)

// 内部底层函数声明
// =================================================================================
uint8_t nrf_read_reg(uint8_t reg);
void nrf_write_reg(uint8_t reg, uint8_t value);
void nrf_read_buf(uint8_t reg, uint8_t *pBuf, uint8_t len);
void nrf_write_buf(uint8_t reg, const uint8_t *pBuf, uint8_t len);


#endif
