#ifndef MW_NRF24L01_H
#define MW_NRF24L01_H

#include "zf_common_headfile.h"
#include "common_types.h"

// =================================================================================
// 外部函数声明
uint8_t nrf24l01_init(void);

void NRF24_RX_Mode(void);

void NRF24_TX_Mode(void);

uint8_t NRF24_TxPacket(uint8_t *txbuf);

uint8_t NRF24_RxPacket(uint8_t *rxbuf);

void RxPacket_to_RCData(uint8_t *rxbuf, RC_DataTypeDef *rcdata);

// =================================================================================
// 以下为内部调用函数声明
// =================================================================================
uint8_t nrf24l01_check(void);

uint8_t hu_m40_check_sum(uint8_t *buf, uint8_t len);

uint8_t hu_m40_return_rc_data(uint8_t *rxbuf);

#endif
