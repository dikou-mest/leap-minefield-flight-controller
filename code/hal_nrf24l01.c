/*********************************************************************************************************************
 * @file        hal_nrf24l01.c
 * @brief       NRF24L01 无线模块驱动实现 (利用zf的SPI库)
 * @version     v1.0
 * @date        2026-01-08
 ********************************************************************************************************************/

#include "hal_nrf24l01.h"


// =================================================================================

// =================================================================================
// 外部接口函数实现
// =================================================================================
// 底层函数(以下)

uint8_t nrf_read_reg(uint8_t reg)
{
    // 利用 zf 库的单字节寄存器读取
    return spi_read_8bit_register(NRF_SPI_NUM, NRF_CMD_READ_REG | reg);
}

void nrf_write_reg(uint8_t reg, uint8_t value)
{
    // 利用 zf 库的单字节寄存器写入
    spi_write_8bit_register(NRF_SPI_NUM, NRF_CMD_WRITE_REG | reg, value);
}

void nrf_read_buf(uint8_t reg, uint8_t *pBuf, uint8_t len)
{
    // 利用 zf 库的多字节寄存器读取
    spi_read_8bit_registers(NRF_SPI_NUM, NRF_CMD_READ_REG | reg, pBuf, len);
}

void nrf_write_buf(uint8_t reg, const uint8_t *pBuf, uint8_t len)
{
    // 利用 zf 库的多字节寄存器写入
    spi_write_8bit_registers(NRF_SPI_NUM, NRF_CMD_WRITE_REG | reg, pBuf, len);
}

/*以上为nrf24l01读写函数*/

