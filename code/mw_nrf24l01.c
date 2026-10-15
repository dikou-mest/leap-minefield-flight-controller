#include "mw_nrf24l01.h"

// =================================================================================
// 内部变量定义
// =================================================================================
const uint8_t TX_ADDRESS[TX_ADR_WIDTH] = "HXFB0";
const uint8_t RX_ADDRESS[TX_ADR_WIDTH] = "HXFB0";

/**
 * @brief NRF24L01初始化
 * @note  调用此函数前请确保 SPI1 已在 hal_init 中初始化
 * @return 1:成功, 0:失败
 */
uint8_t nrf24l01_init(void)
{
    // 初始化 CE 和 IRQ 引脚
    gpio_init(NRF_CE_PIN, GPO, 0, GPO_PUSH_PULL); // CE 输出低电平 (待机)
    gpio_init(NRF_IRQ_PIN, GPI, 0, GPI_PULL_UP);  // IRQ 输入上拉
    gpio_low(NRF_CE_PIN);                         // 确保进入待机模式

    return nrf24l01_check();
}

// 配置为接收模式
void NRF24_RX_Mode(void)
{
    gpio_low(NRF_CE_PIN);                                                                       // 确保进入待机模式
    nrf_write_buf(NRF_CMD_WRITE_REG + NRF_REG_TX_ADDR, (uint8_t *)TX_ADDRESS, TX_ADR_WIDTH);    // 配置发送地址
    nrf_write_buf(NRF_CMD_WRITE_REG + NRF_REG_RX_ADDR_P0, (uint8_t *)RX_ADDRESS, TX_ADR_WIDTH); // 配置接收地址

    nrf_write_reg(NRF_CMD_WRITE_REG + NRF_REG_EN_AA, 0x01);              // 开启通道0自动应答
    nrf_write_reg(NRF_CMD_WRITE_REG + NRF_REG_EN_RXADDR, 0x01);          // 开启通道0接收地址
    nrf_write_reg(NRF_CMD_WRITE_REG + NRF_REG_RF_CH, 25);                // 射频通道 2425MHz
    nrf_write_reg(NRF_CMD_WRITE_REG + NRF_REG_RX_PW_P0, RX_PLOAD_WIDTH); // 数据宽度 16字节
    nrf_write_reg(NRF_CMD_WRITE_REG + NRF_REG_RF_SETUP, 0x25);           // 250kbps, 0dBm (适配遥感常用低速)

    nrf_write_reg(NRF_CMD_WRITE_REG + NRF_REG_CONFIG, 0x0F);
    // Bit 3 (EN_CRC) = 1 : 开启 CRC 校验
    // Bit 2 (CRCO)   = 1 : CRC 模式为 2字节 (16位)
    // Bit 1 (PWR_UP) = 1 : 上电
    // Bit 0 (PRIM_RX)= 1 : 接收模式 (若为发送模式则置0)
    gpio_high(NRF_CE_PIN);
}

// 3. 配置为发送模式 (TX Mode)
void NRF24_TX_Mode(void)
{
    gpio_low(NRF_CE_PIN);

    // 写TX地址 (发送给谁)
    nrf_write_buf(NRF_CMD_WRITE_REG + NRF_REG_TX_ADDR, (uint8_t *)TX_ADDRESS, TX_ADR_WIDTH);
    // 写RX地址 (为了接收对方的自动应答 ACK，必须和TX地址一样)
    nrf_write_buf(NRF_CMD_WRITE_REG + NRF_REG_RX_ADDR_P0, (uint8_t *)TX_ADDRESS, TX_ADR_WIDTH);

    // 配置参数
    nrf_write_reg(NRF_CMD_WRITE_REG + NRF_REG_EN_AA, 0x01); // 开启ACK
    nrf_write_reg(NRF_CMD_WRITE_REG + NRF_REG_EN_RXADDR, 0x01);
    nrf_write_reg(NRF_CMD_WRITE_REG + NRF_REG_RF_CH, 25);                // 2425MHz
    nrf_write_reg(NRF_CMD_WRITE_REG + NRF_REG_RX_PW_P0, RX_PLOAD_WIDTH); // 数据宽度 16字节

    nrf_write_reg(NRF_CMD_WRITE_REG + NRF_REG_SETUP_RETR, 0x1A); // 自动重发: 等500us, 重发10次
    nrf_write_reg(NRF_CMD_WRITE_REG + NRF_REG_RF_SETUP, 0x25);   // 250kbps

    // 启动发送配置
    // PRIM_RX = 0 (发送模式)
    nrf_write_reg(NRF_CMD_WRITE_REG + NRF_REG_CONFIG, 0x0E);

    gpio_high(NRF_CE_PIN);
}

// 4. 发送一包数据 (返回 0:成功, 1:失败)
uint8_t NRF24_TxPacket(uint8_t *txbuf)
{
    uint8_t status = 0x00;

    NRF_CE_LOW();
    // 写入数据到 TX FIFO
    nrf_write_buf(NRF_CMD_WR_TX_PLOAD, txbuf, RX_PLOAD_WIDTH);
    NRF_CE_HIGH(); // 触发发送（需要至少10us高脉冲）

    // 等待发送完成 (检查 STATUS 寄存器)
    while (1)
    {
        status = nrf_read_reg(NRF_REG_STATUS);

        if (status & 0x20)                                           // 接收中断标志位
        {                                                            // TX_DS: 发送完成 (收到ACK)
            nrf_write_reg(NRF_CMD_WRITE_REG + NRF_REG_STATUS, 0x20); // 清除标志位
            return 0;                                                // 成功
        }

        if (status & 0x10)
        {                                                            // MAX_RT: 达到最大重发次数 (发送失败)
            nrf_write_reg(NRF_CMD_WRITE_REG + NRF_REG_STATUS, 0x10); // 清除标志位
            nrf_write_reg(NRF_CMD_FLUSH_TX, 0xFF);                   // 清空卡住的数据
            return 1;                                                // 失败
        }
    }
}

// 5. 检查并读取数据 (返回 0:成功收到, 1:无数据)
uint8_t NRF24_RxPacket(uint8_t *rxbuf)
{
    uint16_t ticks1 = 500;
    while (ticks1--)
        ;
    uint8_t status;
    status = nrf_read_reg(NRF_REG_STATUS);

    if (status & 0x40)
    {
        // 初始化rxbuf数组(将lx,ly,rx,ry设为中值)
        for (int i = 4; i <= 7; i++)
            rxbuf[i] = 0x80; // 取遥感的中值(128)

        rxbuf[8] = 0; // rxbuf[8]数据帧代表四个按键的状态，初始化为0(未按下)
        nrf_read_buf(NRF_CMD_RD_RX_PLOAD, rxbuf, RX_PLOAD_WIDTH);
        // 清除中断标志
        if (rxbuf[0] == 1 && rxbuf[1] == 3 && rxbuf[15] == hu_m40_check_sum(rxbuf, 15)) // 校验成功
        {
            // printf("收到正确数据包\r\n");
            nrf_write_reg(NRF_CMD_WRITE_REG + NRF_REG_STATUS, 0x40);
            uint8_t ret = hu_m40_return_rc_data(rxbuf);
            return ret | 0; // 成功
        }

        return 1; // 失败
    }
    return 1; // 无数据
}

// 数据包解析函数
void RxPacket_to_RCData(uint8_t *rxbuf, RC_DataTypeDef *rcdata)
{
    rcdata->R_X_Value = rxbuf[4];
    rcdata->R_Y_Value = rxbuf[5];
    rcdata->L_X_Value = rxbuf[6];
    rcdata->L_Y_Value = rxbuf[7];

    rcdata->botton_1 = (rxbuf[8] & 0x01) > 0;
    rcdata->botton_2 = (rxbuf[8] & 0x02) > 0;
    rcdata->botton_3 = (rxbuf[8] & 0x04) > 0;
    rcdata->botton_4 = (rxbuf[8] & 0x08) > 0;
}




/*以下为nrf24l01内部调用函数*/

/**
 * @brief 检查NRF24L01是否在线
 * @return 1:成功, 0:失败
 */
uint8_t nrf24l01_check(void)
{
    uint8_t buf[5];
    uint8_t i;
    uint8_t *ptr = (uint8_t *)NRF24L01_TEST_ADDR;
    // 写入测试地址并读回对比
    nrf_write_buf(NRF_REG_TX_ADDR | NRF_CMD_WRITE_REG, ptr, 5);
    nrf_read_buf(NRF_REG_TX_ADDR | NRF_CMD_READ_REG, buf, 5);

    for (i = 0; i < 5; i++)
    {
        if (buf[i] != *ptr++)
            return 0;
    }
    return 1;
}

uint8_t hu_m40_check_sum(uint8_t *buf, uint8_t len)
{
    uint8_t i, sum;
    sum = 0;
    for (i = 0; i < len; i++)
    {
        sum += buf[i];
    }

    return sum;
}

// 0:成功, 1:失败 ,发回接收到的数据，实现rc的握手功能
uint8_t hu_m40_return_rc_data(uint8_t *rxbuf)
{
    uint8_t dat[16];

    for (uint8_t i = 0; i < 16; i++)
    {
        dat[i] = rxbuf[i];
    }
    // 返回数据到遥控器
    dat[0] = 0x01;     // 固定为1
    dat[1] = 0x83;     // 功能码
    dat[2] = rxbuf[2]; // 序号
    dat[3] = 11;       // 长度
    dat[4] = RX_ADDRESS[0];
    dat[5] = RX_ADDRESS[1];
    dat[6] = RX_ADDRESS[2];
    dat[7] = RX_ADDRESS[3];
    dat[8] = RX_ADDRESS[4];
    dat[15] = hu_m40_check_sum(dat, 15);
    NRF24_TX_Mode();
    uint8_t ret = NRF24_TxPacket(dat);
    NRF24_RX_Mode();
    return ret;
}
