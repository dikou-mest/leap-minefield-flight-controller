#include "hal_protocol.h"
#include "zf_common_headfile.h"
#include "mw_attitude.h"
#include "mw_control.h"
#include <math.h>
#include <string.h>

#if PROTOCOL_ENABLE

/* 根据 app_config.h 中的 PROTOCOL_UART_PORT 绑定逐飞底层串口资源 */
#if (PROTOCOL_UART_PORT == PROTOCOL_UART_PORT_0)
#define PROTO_UART_IDX          (UART_0)
#define PROTO_UART_TX_PIN       (UART0_TX_P14_0)
#define PROTO_UART_RX_PIN       (UART0_RX_P14_1)
#elif (PROTOCOL_UART_PORT == PROTOCOL_UART_PORT_1)
#define PROTO_UART_IDX          (UART_1)
#define PROTO_UART_TX_PIN       (UART1_TX_P33_12)
#define PROTO_UART_RX_PIN       (UART1_RX_P33_13)
#elif (PROTOCOL_UART_PORT == PROTOCOL_UART_PORT_2)
#define PROTO_UART_IDX          (UART_2)
#define PROTO_UART_TX_PIN       (UART2_TX_P10_5)
#define PROTO_UART_RX_PIN       (UART2_RX_P10_6)
#else
#error "Unsupported PROTOCOL_UART_PORT in app_config.h"
#endif

#define PROTO_RX_FIFO_SIZE      (256u)
#define PROTO_PARSE_BUF_SIZE    (128u)
#define PROTO_MAX_RX_PAYLOAD    (64u)
#define PROTO_TELEM_PIT         (CCU61_CH0)

/* CRC-16/CCITT-FALSE 查表表项 (多项式 0x1021, 初始值 0xFFFF, 结果不反转不异或) */
static const uint16_t s_crc16_table[256] = {
    0x0000u, 0x1021u, 0x2042u, 0x3063u, 0x4084u, 0x50A5u, 0x60C6u, 0x70E7u,
    0x8108u, 0x9129u, 0xA14Au, 0xB16Bu, 0xC18Cu, 0xD1ADu, 0xE1CEu, 0xF1EFu,
    0x1231u, 0x0210u, 0x3273u, 0x2252u, 0x52B5u, 0x4294u, 0x72F7u, 0x62D6u,
    0x9339u, 0x8318u, 0xB37Bu, 0xA35Au, 0xD3BDu, 0xC39Cu, 0xF3FFu, 0xE3DEu,
    0x2462u, 0x3443u, 0x0420u, 0x1401u, 0x64E6u, 0x74C7u, 0x44A4u, 0x5485u,
    0xA56Au, 0xB54Bu, 0x8528u, 0x9509u, 0xE5EEu, 0xF5CFu, 0xC5ACu, 0xD58Du,
    0x3653u, 0x2672u, 0x1611u, 0x0630u, 0x76D7u, 0x66F6u, 0x5695u, 0x46B4u,
    0xB75Bu, 0xA77Au, 0x9719u, 0x8738u, 0xF7DFu, 0xE7FEu, 0xD79Du, 0xC7BCu,
    0x48C4u, 0x58E5u, 0x6886u, 0x78A7u, 0x0840u, 0x1861u, 0x2802u, 0x3823u,
    0xC9CCu, 0xD9EDu, 0xE98Eu, 0xF9AFu, 0x8948u, 0x9969u, 0xA90Au, 0xB92Bu,
    0x5AF5u, 0x4AD4u, 0x7AB7u, 0x6A96u, 0x1A71u, 0x0A50u, 0x3A33u, 0x2A12u,
    0xDBFDu, 0xCBDCu, 0xFBBFu, 0xEB9Eu, 0x9B79u, 0x8B58u, 0xBB3Bu, 0xAB1Au,
    0x6CA6u, 0x7C87u, 0x4CE4u, 0x5CC5u, 0x2C22u, 0x3C03u, 0x0C60u, 0x1C41u,
    0xEDAEu, 0xFD8Fu, 0xCDECu, 0xDDCDu, 0xAD2Au, 0xBD0Bu, 0x8D68u, 0x9D49u,
    0x7E97u, 0x6EB6u, 0x5ED5u, 0x4EF4u, 0x3E13u, 0x2E32u, 0x1E51u, 0x0E70u,
    0xFF9Fu, 0xEFBEu, 0xDFDDu, 0xCFFCu, 0xBF1Bu, 0xAF3Au, 0x9F59u, 0x8F78u,
    0x9188u, 0x81A9u, 0xB1CAu, 0xA1EBu, 0xD10Cu, 0xC12Du, 0xF14Eu, 0xE16Fu,
    0x1080u, 0x00A1u, 0x30C2u, 0x20E3u, 0x5004u, 0x4025u, 0x7046u, 0x6067u,
    0x83B9u, 0x9398u, 0xA3FBu, 0xB3DAu, 0xC33Du, 0xD31Cu, 0xE37Fu, 0xF35Eu,
    0x02B1u, 0x1290u, 0x22F3u, 0x32D2u, 0x4235u, 0x5214u, 0x6277u, 0x7256u,
    0xB5EAu, 0xA5CBu, 0x95A8u, 0x8589u, 0xF56Eu, 0xE54Fu, 0xD52Cu, 0xC50Du,
    0x34E2u, 0x24C3u, 0x14A0u, 0x0481u, 0x7466u, 0x6447u, 0x5424u, 0x4405u,
    0xA7DBu, 0xB7FAu, 0x8799u, 0x97B8u, 0xE75Fu, 0xF77Eu, 0xC71Du, 0xD73Cu,
    0x26D3u, 0x36F2u, 0x0691u, 0x16B0u, 0x6657u, 0x7676u, 0x4615u, 0x5634u,
    0xD94Cu, 0xC96Du, 0xF90Eu, 0xE92Fu, 0x99C8u, 0x89E9u, 0xB98Au, 0xA9ABu,
    0x5844u, 0x4865u, 0x7806u, 0x6827u, 0x18C0u, 0x08E1u, 0x3882u, 0x28A3u,
    0xCB7Du, 0xDB5Cu, 0xEB3Fu, 0xFB1Eu, 0x8BF9u, 0x9BD8u, 0xABBBu, 0xBB9Au,
    0x4A75u, 0x5A54u, 0x6A37u, 0x7A16u, 0x0AF1u, 0x1AD0u, 0x2AB3u, 0x3A92u,
    0xFD2Eu, 0xED0Fu, 0xDD6Cu, 0xCD4Du, 0xBDAAu, 0xAD8Bu, 0x9DE8u, 0x8DC9u,
    0x7C26u, 0x6C07u, 0x5C64u, 0x4C45u, 0x3CA2u, 0x2C83u, 0x1CE0u, 0x0CC1u,
    0xEF1Fu, 0xFF3Eu, 0xCF5Du, 0xDF7Cu, 0xAF9Bu, 0xBFBAu, 0x8FD9u, 0x9FF8u,
    0x6E17u, 0x7E36u, 0x4E55u, 0x5E74u, 0x2E93u, 0x3EB2u, 0x0ED1u, 0x1EF0u
};

static fifo_struct s_proto_rx_fifo;
static uint8       s_proto_rx_fifo_buf[PROTO_RX_FIFO_SIZE];
static uint8_t     s_parse_buf[PROTO_PARSE_BUF_SIZE];
static uint32_t    s_parse_len = 0u;

static uint8_t     s_has_received_reliable = 0u;
static uint8_t     s_last_reliable_seq = 0u;
static uint8_t     s_telem_tx_seq = 0u;
static uint8_t     s_ack_tx_seq = 0u;
static volatile uint8_t s_proto_initialized = 0u;

static void hal_protocol_put_u16_le(uint8_t *dst, uint16_t val)
{
    dst[0] = (uint8_t)(val & 0xFFu);
    dst[1] = (uint8_t)((val >> 8) & 0xFFu);
}

static void hal_protocol_put_i16_le(uint8_t *dst, int16_t val)
{
    hal_protocol_put_u16_le(dst, (uint16_t)val);
}

static int16_t hal_protocol_float_to_i16(float val, float scale, int32 min_val, int32 max_val, uint8_t wrap_180)
{
    if (!(val == val))
    {
        return 0;
    }
    if (wrap_180)
    {
        float wrapped = fmodf(val + 180.0f, 360.0f);
        if (wrapped < 0.0f)
        {
            wrapped += 360.0f;
        }
        val = wrapped - 180.0f;
    }
    float scaled = val * scale;
    int32 rounded = (int32)(scaled >= 0.0f ? (scaled + 0.5f) : (scaled - 0.5f));
    return (int16_t)func_limit_ab(rounded, min_val, max_val);
}

static uint16_t hal_protocol_duty_to_u16(float motor_val)
{
    if (!(motor_val > 0.0f))
    {
        return 0u;
    }
    float scaled = motor_val * 10.0f + 0.5f;
    if (scaled >= 10000.0f)
    {
        return 10000u;
    }
    return (uint16_t)scaled;
}

static uint32_t hal_protocol_wrap_frame(uint8_t *out_buf, uint32_t max_len, uint8_t msg_type, uint8_t seq_num, const uint8_t *payload, uint8_t payload_len)
{
    uint32_t total_len = 9u + (uint32_t)payload_len;
    if (out_buf == NULL || max_len < total_len)
    {
        return 0u;
    }
    if (payload_len > 0u && payload == NULL)
    {
        return 0u;
    }

    out_buf[0] = PROTOCOL_FRAME_HEADER_0;
    out_buf[1] = PROTOCOL_FRAME_HEADER_1;
    out_buf[2] = PROTOCOL_VERSION;
    out_buf[3] = PROTOCOL_NODE_FLIGHT;
    out_buf[4] = msg_type;
    out_buf[5] = seq_num;
    out_buf[6] = payload_len;
    if (payload_len > 0u)
    {
        memcpy(&out_buf[7], payload, payload_len);
    }

    uint16_t crc = hal_protocol_calc_crc16(&out_buf[2], 5u + (uint32_t)payload_len);
    hal_protocol_put_u16_le(&out_buf[7u + payload_len], crc);
    return total_len;
}

static void hal_protocol_send_ack(uint8_t acked_seq)
{
    uint8_t ack_pkt[PROTOCOL_FRAME_LEN_ACK];
    uint32_t len = hal_protocol_pack_ack(ack_pkt, sizeof(ack_pkt), acked_seq);
    if (len == PROTOCOL_FRAME_LEN_ACK)
    {
        /* 仅屏蔽 20ms 遥测发送定时器，防止主循环发 ACK 时与 CCU61_CH0 串口发送交错 */
        pit_disable(PROTO_TELEM_PIT);
        uart_write_buffer(PROTO_UART_IDX, ack_pkt, (uint32)len);
        pit_enable(PROTO_TELEM_PIT);
    }
}

static void hal_protocol_stop_flight_outputs(void)
{
    PID_Flag = 0u;
    throttle_Flag = 0u;
    base_throttle = 0.0f;
    motor_speed.motor1 = 0.0f;
    motor_speed.motor2 = 0.0f;
    motor_speed.motor3 = 0.0f;
    motor_speed.motor4 = 0.0f;
    all_pid_reset();
    motor_stop_all();
}

static void hal_protocol_handle_estop(uint8_t seq_num, const flight_cmd_estop_payload_t *estop)
{
    uint32 irq_state = interrupt_global_disable();
    g_sys_status.last_cmd_seq = seq_num;

    if (estop->action == 0x01u)
    {
        /* ESTOP_ASSERT: 置锁存、停机、复位 PID 并切至 SYS_STATE_ERROR */
        g_sys_status.estop_latched = 1u;
        hal_protocol_stop_flight_outputs();
        g_sys_status.state = SYS_STATE_ERROR;
    }
    else if (estop->action == 0x00u)
    {
        /* ESTOP_CLEAR: 清除急停锁存，禁止直接恢复运转；仅在无硬件/倾角异常时允许退回 READY */
        hal_protocol_stop_flight_outputs();
        g_sys_status.estop_latched = 0u;

        if (g_sys_status.imu_fault == 0u &&
            fabsf(currnet_attitude.roll) < 40.0f &&
            fabsf(currnet_attitude.pitch) < 40.0f)
        {
            g_sys_status.tilt_fault = 0u;
            if (g_sys_status.state == SYS_STATE_ERROR)
            {
                g_sys_status.state = SYS_STATE_READY;
            }
        }
    }

    interrupt_global_enable(irq_state);
}

static void hal_protocol_slide_one_byte(void)
{
    if (s_parse_len > 0u)
    {
        memmove(s_parse_buf, &s_parse_buf[1], s_parse_len - 1u);
        s_parse_len--;
    }
}

static void hal_protocol_process_byte(uint8_t byte)
{
    if (s_parse_len >= PROTO_PARSE_BUF_SIZE)
    {
        hal_protocol_slide_one_byte();
    }
    s_parse_buf[s_parse_len++] = byte;

    while (s_parse_len >= 2u)
    {
        if (s_parse_buf[0] != PROTOCOL_FRAME_HEADER_0 || s_parse_buf[1] != PROTOCOL_FRAME_HEADER_1)
        {
            uint32_t next_aa = 1u;
            while (next_aa < s_parse_len && s_parse_buf[next_aa] != PROTOCOL_FRAME_HEADER_0)
            {
                next_aa++;
            }
            memmove(s_parse_buf, &s_parse_buf[next_aa], s_parse_len - next_aa);
            s_parse_len -= next_aa;
            continue;
        }

        if (s_parse_len < 7u)
        {
            break;
        }

        uint8_t version     = s_parse_buf[2];
        uint8_t node_id     = s_parse_buf[3];
        uint8_t msg_type    = s_parse_buf[4];
        uint8_t seq_num     = s_parse_buf[5];
        uint8_t payload_len = s_parse_buf[6];

        /* 下位机只接收来自上位机 Master (NodeID = 0x01) 且长度合法的指令帧 */
        if (version != PROTOCOL_VERSION || node_id != PROTOCOL_NODE_MASTER || payload_len > PROTO_MAX_RX_PAYLOAD)
        {
            hal_protocol_slide_one_byte();
            continue;
        }

        if (msg_type == PROTOCOL_MSG_ESTOP && payload_len != PROTOCOL_PAYLOAD_LEN_ESTOP)
        {
            hal_protocol_slide_one_byte();
            continue;
        }

        /* 0x10/0x11/0x12/0x20/0x02 属于 BEST_EFFORT，其余可靠帧等待整帧收齐校验 CRC */
        uint32_t total_frame_len = 7u + (uint32_t)payload_len + 2u;
        if (s_parse_len < total_frame_len)
        {
            break;
        }

        uint16_t rx_crc = (uint16_t)s_parse_buf[7u + payload_len] |
                          ((uint16_t)s_parse_buf[8u + payload_len] << 8);
        uint16_t calc_crc = hal_protocol_calc_crc16(&s_parse_buf[2], 5u + (uint32_t)payload_len);
        if (rx_crc != calc_crc)
        {
            hal_protocol_slide_one_byte();
            continue;
        }

        /* 合法帧处理与 QoS 分流 */
        if (msg_type == PROTOCOL_MSG_ESTOP)
        {
            uint8_t diff = (uint8_t)(seq_num - s_last_reliable_seq);
            uint8_t is_new_data = (uint8_t)(!s_has_received_reliable || (diff > 0u && diff < 128u));
            if (is_new_data)
            {
                flight_cmd_estop_payload_t estop;
                s_has_received_reliable = 1u;
                s_last_reliable_seq = seq_num;
                memcpy(&estop, &s_parse_buf[7], PROTOCOL_PAYLOAD_LEN_ESTOP);
                hal_protocol_handle_estop(seq_num, &estop);
            }
            hal_protocol_send_ack(seq_num);
        }
        else if (msg_type != PROTOCOL_MSG_ACK &&
                 msg_type != PROTOCOL_MSG_FLIGHT_TELEMETRY &&
                 msg_type != 0x10u && msg_type != 0x11u && msg_type != 0x20u)
        {
            /* 未知 RELIABLE 指令：执行去重并回传 ACK，防止上位机 ARQ 进入 EXHAUSTED */
            uint8_t diff = (uint8_t)(seq_num - s_last_reliable_seq);
            if (!s_has_received_reliable || (diff > 0u && diff < 128u))
            {
                s_has_received_reliable = 1u;
                s_last_reliable_seq = seq_num;
            }
            hal_protocol_send_ack(seq_num);
        }

        memmove(s_parse_buf, &s_parse_buf[total_frame_len], s_parse_len - total_frame_len);
        s_parse_len -= total_frame_len;
    }
}

uint16_t hal_protocol_calc_crc16(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFu;
    for (uint32_t i = 0u; i < len; i++)
    {
        crc = ((uint16_t)(crc << 8)) ^ s_crc16_table[(uint8_t)((crc >> 8) ^ data[i])];
    }
    return crc;
}

uint32_t hal_protocol_pack_ack(uint8_t *out_buf, uint32_t max_len, uint8_t acked_seq)
{
    return hal_protocol_wrap_frame(out_buf, max_len, PROTOCOL_MSG_ACK, s_ack_tx_seq++, &acked_seq, PROTOCOL_PAYLOAD_LEN_ACK);
}

uint32_t hal_protocol_pack_telemetry(uint8_t *out_buf, uint32_t max_len, uint8_t seq, const flight_telemetry_payload_t *payload)
{
    uint8_t raw[PROTOCOL_PAYLOAD_LEN_TELEM];
    if (payload == NULL)
    {
        return 0u;
    }

    raw[0]  = payload->arm_status;
    raw[1]  = payload->sys_state;
    hal_protocol_put_u16_le(&raw[2],  payload->duty[0]);
    hal_protocol_put_u16_le(&raw[4],  payload->duty[1]);
    hal_protocol_put_u16_le(&raw[6],  payload->duty[2]);
    hal_protocol_put_u16_le(&raw[8],  payload->duty[3]);
    raw[10] = payload->throttle_stage;
    raw[11] = payload->status_flags;
    hal_protocol_put_i16_le(&raw[12], payload->roll);
    hal_protocol_put_i16_le(&raw[14], payload->pitch);
    hal_protocol_put_i16_le(&raw[16], payload->yaw);
    hal_protocol_put_u16_le(&raw[18], payload->tof_dist_mm);
    hal_protocol_put_u16_le(&raw[20], payload->target_alt_mm);
    hal_protocol_put_i16_le(&raw[22], payload->flow_vx);
    hal_protocol_put_i16_le(&raw[24], payload->flow_vy);
    hal_protocol_put_u16_le(&raw[26], payload->base_throttle);

    return hal_protocol_wrap_frame(out_buf, max_len, PROTOCOL_MSG_FLIGHT_TELEMETRY, seq, raw, PROTOCOL_PAYLOAD_LEN_TELEM);
}

void hal_protocol_init(void)
{
    /* CRC-16/CCITT-FALSE 标准向量自检: "123456789" -> 0x29B1，不调用 zf_assert 避免污染串口 */
    static const uint8_t vec[] = "123456789";
    if (hal_protocol_calc_crc16(vec, 9u) != 0x29B1u)
    {
        while (1)
        {
        }
    }

    if (s_proto_initialized)
    {
        return;
    }

    s_parse_len = 0u;
    s_has_received_reliable = 0u;
    s_last_reliable_seq = 0u;
    s_telem_tx_seq = 0u;
    s_ack_tx_seq = 0u;

    fifo_init(&s_proto_rx_fifo, FIFO_DATA_8BIT, s_proto_rx_fifo_buf, PROTO_RX_FIFO_SIZE);

    /* 严格在 uart_init 之后立即使能 uart_rx_interrupt，避免 zf_driver_uart 静态句柄错位 */
    uart_init(PROTO_UART_IDX, PROTOCOL_UART_BAUDRATE, PROTO_UART_TX_PIN, PROTO_UART_RX_PIN);
    uart_rx_interrupt(PROTO_UART_IDX, 1u);

    s_proto_initialized = 1u;

    /* 启动独立低优先级 20ms(50Hz) 遥测发送定时中断，防止高优控制环等待串口 */
    pit_ms_init(PROTO_TELEM_PIT, PROTOCOL_TELEM_PERIOD_MS);
}

void hal_protocol_uart_rx_irq_handler(void)
{
    uint8 rx_byte = 0u;
    if (!s_proto_initialized)
    {
        uart_query_byte(PROTO_UART_IDX, &rx_byte);
        return;
    }

    while (uart_query_byte(PROTO_UART_IDX, &rx_byte))
    {
        fifo_write_element(&s_proto_rx_fifo, (uint32)rx_byte);
    }
}

void hal_protocol_poll_rx(void)
{
    uint8_t chunk[64];
    uint32_t read_len;

    if (!s_proto_initialized)
    {
        return;
    }

    for (;;)
    {
        uint32 irq_state = interrupt_global_disable();
        uint32 used = fifo_used(&s_proto_rx_fifo);
        if (used == 0u)
        {
            interrupt_global_enable(irq_state);
            break;
        }
        read_len = (used > (uint32)sizeof(chunk)) ? (uint32)sizeof(chunk) : used;
        fifo_read_buffer(&s_proto_rx_fifo, chunk, &read_len, FIFO_READ_AND_CLEAN);
        interrupt_global_enable(irq_state);

        for (uint32_t i = 0u; i < read_len; i++)
        {
            hal_protocol_process_byte(chunk[i]);
        }
    }
}

void hal_protocol_pit_callback(void)
{
    flight_telemetry_payload_t telem;
    uint8_t tx_pkt[PROTOCOL_FRAME_LEN_TELEM];
    uint8_t pid_active;
    uint8_t estop;
    uint8_t tilt;
    uint8_t imu_err;
    uint8_t state;
    uint8_t stage;
    motor_speed_t m_snap;
    attitude_t att_snap;
    Tof_t tof_snap;
    Flow_t flow_snap;
    int16_t alt_tgt_snap;
    float base_thr_snap;

    if (!s_proto_initialized)
    {
        return;
    }

    /* 在短临界区内完成飞行数据快照，避免 2ms 飞控控制环抢占造成半更新数据 */
    uint32 irq_state = interrupt_global_disable();
    pid_active    = PID_Flag;
    estop         = g_sys_status.estop_latched;
    tilt          = g_sys_status.tilt_fault;
    imu_err       = g_sys_status.imu_fault;
    state         = (uint8_t)g_sys_status.state;
    stage         = throttle_Flag;
    m_snap        = motor_speed;
    att_snap      = currnet_attitude;
    tof_snap      = Tof;
    flow_snap     = flow;
    alt_tgt_snap  = altitude_Target;
    base_thr_snap = base_throttle;
    interrupt_global_enable(irq_state);

    telem.arm_status = (uint8_t)((pid_active != 0u && estop == 0u && tilt == 0u && imu_err == 0u &&
                                  state != (uint8_t)SYS_STATE_ERROR) ? 1u : 0u);
    telem.sys_state = state;
    telem.throttle_stage = stage;
    telem.status_flags = (uint8_t)(((pid_active != 0u) ? 0x01u : 0u) |
                                   ((estop != 0u)      ? 0x02u : 0u) |
                                   ((tilt != 0u)       ? 0x04u : 0u));

    /* 零油门解锁硬门限：未解锁或 throttle_Flag == 0 阶段强制输出占空比 0 */
    if (telem.arm_status == 0u || telem.throttle_stage == 0u)
    {
        telem.duty[0] = 0u;
        telem.duty[1] = 0u;
        telem.duty[2] = 0u;
        telem.duty[3] = 0u;
    }
    else
    {
        telem.duty[0] = hal_protocol_duty_to_u16(m_snap.motor1);
        telem.duty[1] = hal_protocol_duty_to_u16(m_snap.motor2);
        telem.duty[2] = hal_protocol_duty_to_u16(m_snap.motor3);
        telem.duty[3] = hal_protocol_duty_to_u16(m_snap.motor4);
    }

    telem.roll          = hal_protocol_float_to_i16(att_snap.roll,  10.0f, -1800, 1800, 1u);
    telem.pitch         = hal_protocol_float_to_i16(att_snap.pitch, 10.0f,  -900,  900, 0u);
    telem.yaw           = hal_protocol_float_to_i16(att_snap.yaw,   10.0f, -1800, 1800, 1u);
    telem.tof_dist_mm   = (uint16_t)tof_snap.filter_Dist;
    telem.target_alt_mm = (uint16_t)((alt_tgt_snap > 0) ? alt_tgt_snap : 0);
    telem.flow_vx       = hal_protocol_float_to_i16(flow_snap.x_dot, 10.0f, -32767, 32767, 0u);
    telem.flow_vy       = hal_protocol_float_to_i16(flow_snap.y_dot, 10.0f, -32767, 32767, 0u);
    telem.base_throttle = (uint16_t)hal_protocol_float_to_i16(base_thr_snap, 1.0f, 0, 1000, 0u);

    uint32_t pkt_len = hal_protocol_pack_telemetry(tx_pkt, sizeof(tx_pkt), s_telem_tx_seq++, &telem);
    if (pkt_len == PROTOCOL_FRAME_LEN_TELEM)
    {
        uart_write_buffer(PROTO_UART_IDX, tx_pkt, (uint32)pkt_len);
    }
}

#else

void     hal_protocol_init(void) {}
uint16_t hal_protocol_calc_crc16(const uint8_t *data, uint32_t len) { (void)data; (void)len; return 0u; }
uint32_t hal_protocol_pack_ack(uint8_t *out_buf, uint32_t max_len, uint8_t acked_seq) { (void)out_buf; (void)max_len; (void)acked_seq; return 0u; }
uint32_t hal_protocol_pack_telemetry(uint8_t *out_buf, uint32_t max_len, uint8_t seq, const flight_telemetry_payload_t *payload) { (void)out_buf; (void)max_len; (void)seq; (void)payload; return 0u; }
void     hal_protocol_uart_rx_irq_handler(void) {}
void     hal_protocol_poll_rx(void) {}
void     hal_protocol_pit_callback(void) {}

#endif
