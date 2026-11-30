#ifndef CODE_HAL_PROTOCOL_H_
#define CODE_HAL_PROTOCOL_H_

#include "zf_common_typedef.h"
#include "app_config.h"

/* ================= 链路层与节点常量 (comm_hub V1.1) ================= */
#define PROTOCOL_FRAME_HEADER_0         (0xAAu)
#define PROTOCOL_FRAME_HEADER_1         (0x55u)
#define PROTOCOL_VERSION                (0x01u)

#define PROTOCOL_NODE_MASTER            (0x01u)
#define PROTOCOL_NODE_FLIGHT            (0x04u)

#define PROTOCOL_MSG_ACK                (0x02u)
#define PROTOCOL_MSG_ESTOP              (0x05u)
#define PROTOCOL_MSG_FLIGHT_TELEMETRY   (0x12u)

#define PROTOCOL_PAYLOAD_LEN_ACK        (1u)
#define PROTOCOL_PAYLOAD_LEN_ESTOP      (1u)
#define PROTOCOL_PAYLOAD_LEN_TELEM      (28u)

#define PROTOCOL_FRAME_LEN_ACK          (9u + PROTOCOL_PAYLOAD_LEN_ACK)     /* 10 B */
#define PROTOCOL_FRAME_LEN_ESTOP        (9u + PROTOCOL_PAYLOAD_LEN_ESTOP)   /* 10 B */
#define PROTOCOL_FRAME_LEN_TELEM        (9u + PROTOCOL_PAYLOAD_LEN_TELEM)   /* 37 B */

#define PROTOCOL_TELEM_PERIOD_MS        (20u)   /* 50 Hz 遥测上报周期 */
/* ===================================================================== */

typedef struct
{
    uint8_t  arm_status;
    uint8_t  sys_state;
    uint16_t duty[4];
    uint8_t  throttle_stage;
    uint8_t  status_flags;
    int16_t  roll;
    int16_t  pitch;
    int16_t  yaw;
    uint16_t tof_dist_mm;
    uint16_t target_alt_mm;
    int16_t  flow_vx;
    int16_t  flow_vy;
    uint16_t base_throttle;
} flight_telemetry_payload_t;

typedef struct
{
    uint8_t action; /* 0x01 = ESTOP_ASSERT, 0x00 = ESTOP_CLEAR */
} flight_cmd_estop_payload_t;

void     hal_protocol_init(void);
uint16_t hal_protocol_calc_crc16(const uint8_t *data, uint32_t len);
uint32_t hal_protocol_pack_ack(uint8_t *out_buf, uint32_t max_len, uint8_t acked_seq);
uint32_t hal_protocol_pack_telemetry(uint8_t *out_buf, uint32_t max_len, uint8_t seq, const flight_telemetry_payload_t *payload);
void     hal_protocol_uart_rx_irq_handler(void);
void     hal_protocol_poll_rx(void);
void     hal_protocol_pit_callback(void);

#endif /* CODE_HAL_PROTOCOL_H_ */
