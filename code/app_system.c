#include "app_system.h"

// 全锟斤拷系统状态
system_status_t g_sys_status;
// 全锟街憋拷锟斤拷锟斤拷锟斤拷锟斤拷
uint8_t nrf_data_buf[16];
// 锟斤拷锟节硷拷录锟斤拷锟斤拷锟斤拷锟�
uint32_t tick_overflow_count = 0;

uint8_t throttle_Flag = 0;

uint32_t Test_PWMA = 500;
uint32_t Test_PWMB = 500;
uint32_t Test_PWMC = 500;
uint32_t Test_PWMD = 500;

int8_t Key_Flag = 0;
int8_t Test_Flag = 0;

/**
 * @brief 系统锟斤拷始锟斤拷
 */
void system_init(void)
{
    // 锟斤拷始锟斤拷系统状态
    g_sys_status.state = SYS_STATE_INIT;
    g_sys_status.tick = system_getval_ms();
    g_sys_status.estop_latched = 0;
    g_sys_status.tilt_fault = 0;
    g_sys_status.imu_fault = 0;
    g_sys_status.last_cmd_seq = 0;

    // 锟斤拷始锟斤拷系统时锟斤拷
    clock_init();

#if !PROTOCOL_UART0_BINARY_EN
    // 默锟较碉拷锟皆达拷锟节筹拷始锟斤拷(锟斤拷锟斤拷0)
    debug_init();
#endif

    // 锟斤拷时锟斤拷锟斤拷锟斤拷
    system_start();

    // 硬锟斤拷锟斤拷锟斤拷锟斤拷始锟斤拷(spi锟斤拷uart锟斤拷pwm锟斤拷key锟斤拷始锟斤拷)
//    printf("Initializing hardware abstraction layer...\r\n");
    hal_init();

    // 锟斤拷锟斤拷锟角筹拷始锟斤拷
//    printf("Initializing sensors...\r\n");
    uint8_t ret = imu660ra_init();
    IMU_Check(Gyro_err);
    // 锟斤拷态锟斤拷锟斤拷锟姐法锟斤拷始锟斤拷
    attitude_init_states();
    // 锟斤拷锟斤拷系统锟斤拷始锟斤拷(pid锟斤拷始锟斤拷)
    control_init();
    if (ret)
    {
        g_sys_status.imu_fault = 1;
        system_set_state(SYS_STATE_ERROR);
#if PROTOCOL_ENABLE
        hal_protocol_init();
#endif
        return;
    }

    // nrf24l01锟斤拷始锟斤拷
    // printf("Initializing nrf24l01...\r\n");
    ret = nrf24l01_init();
    if (!ret)
    {
        system_set_state(SYS_STATE_ERROR);
#if PROTOCOL_ENABLE
        hal_protocol_init();
#endif
        return;
    }
    // 锟斤拷锟斤拷nrf24l01为锟斤拷锟斤拷模式
    NRF24_RX_Mode();

    //TF_Luna锟斤拷始锟斤拷
//    Luna_Init();

    key_init(20);

#if (!PROTOCOL_ENABLE || (PROTOCOL_UART_PORT != PROTOCOL_UART_PORT_1))
    Uart_init();
#endif

    //TOF锟斤拷始锟斤拷
    dl1b_init();
//    printf("Initializing dl1b...\r\n");

    //锟斤拷锟斤拷锟斤拷始锟斤拷
    Flow_Init();

    // 锟斤拷锟斤拷锟斤拷始锟斤拷
//    printf("Initializing wireless communication...\r\n");
#if (!PROTOCOL_ENABLE || (PROTOCOL_UART_PORT != PROTOCOL_UART_PORT_2))
    bluetooth_ch9141_init();
#endif

#if PROTOCOL_ENABLE
    hal_protocol_init();
#endif

    // Power on into READY, which is the flight path: it reads the RC receiver
    // and drives target_attitude. Send "TEST" over the bluetooth UART to drop
    // into SYS_STATE_DEBUG (bench tuning) at any time.
    // 系统状态锟斤拷锟斤拷为锟斤拷锟斤拷
    system_set_state(SYS_STATE_READY);
//    printf("System initialization complete!\r\n");

//    // 系统状态为锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟叫讹拷
//    printf("Initializing interrupt...\r\n");
    pit_ms_init(CCU60_CH0, 2);
}

/**
 * @brief 系统锟斤拷循锟斤拷锟斤拷锟斤拷
 */

char fifo_get_data[64];         //锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷
uint32 fifo_flag;               //锟斤拷锟斤拷锟斤拷锟秸憋拷志位

char uart_get_data[10];         //锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷
uint32 uart_flag;               //锟斤拷锟斤拷锟斤拷锟秸憋拷志位

static uint8_t system_check_tilt_fault(const attitude_t *att)
{
    if (att->pitch > 45.0f || att->pitch < -45.0f ||
        att->roll > 45.0f || att->roll < -45.0f)
    {
        g_sys_status.tilt_fault = 1;
        PID_Flag = 0;
        throttle_Flag = 0;
        base_throttle = 0.0f;
        motor_control_stop();
        motor_stop_all();
        system_set_state(SYS_STATE_ERROR);
        return 1;
    }
    return 0;
}

void system_update(void) // 未锟接高度伙拷
{
    // ==================== 锟街诧拷锟斤拷锟斤拷锟斤拷锟斤拷 ====================
    uint8_t nrf_ret;
    RC_DataTypeDef rcdata = {0};   // zero-init: READY reads it before the first RC packet
    Tof_DataTypeDef tofdata = {0};
    uint16_t high = 0;
    attitude_t current_attitude = {0};
    // ==================== 锟街诧拷锟斤拷锟斤拷锟斤拷锟斤拷 ====================
    // printf("state:%d\r\n", system_get_state());

    // 锟斤拷锟斤拷时锟斤拷
    g_sys_status.tick = system_getval_ms() + 42948 * tick_overflow_count; // 锟斤拷锟缴讹拷时42,948ms(uint32锟斤拷锟�)

    if (g_sys_status.last_tick > g_sys_status.tick)
    {
        tick_overflow_count++;
        g_sys_status.tick = system_getval_ms() + 42948 * tick_overflow_count; //  锟斤拷锟斤拷tick
    }

    g_sys_status.last_tick = g_sys_status.tick;

#if PROTOCOL_ENABLE
    hal_protocol_poll_rx();
#endif

    mode_change_buzzer(g_sys_status.state);

    // IMU锟斤拷锟捷伙拷取锟酵革拷锟斤拷锟斤拷态锟斤拷锟斤拷锟斤拷锟叫断斤拷锟斤拷

    // 锟斤拷锟斤拷系统状态执锟叫诧拷同锟侥匡拷锟狡诧拷锟斤拷
    switch (g_sys_status.state) // 一锟姐不锟斤拷锟斤拷锟阶刺�
    {
    case SYS_STATE_INIT: // 锟斤拷始锟斤拷状态
        motor_stop_all();
        break;

    case SYS_STATE_READY: // 锟斤拷锟斤拷状态
        all_pid_reset();  //  锟斤拷止锟斤拷锟斤拷锟斤拷pid锟斤拷锟街碉拷锟铰碉拷锟斤拷俣裙锟斤拷锟�

        // xxx-ms锟斤拷锟斤拷一锟轿讹拷时锟斤拷锟叫断ｏ拷锟斤拷锟斤拷锟叫断ｏ拷锟斤拷锟斤拷锟斤拷态锟斤拷锟斤拷锟皆硷拷pid锟斤拷锟斤拷(pid锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷)
        // nrf锟斤拷锟捷斤拷锟斤拷,锟芥储锟斤拷rcdata锟斤拷
        motor_stop_all();

        if (gpio_get_level(NRF_IRQ_PIN) == 0)
        {
            nrf_ret = NRF24_RxPacket(nrf_data_buf);
            if (nrf_ret == 0)
            {
                g_sys_status.nrf24l01_last_tick = g_sys_status.tick;
                RxPacket_to_RCData(nrf_data_buf, &rcdata);
                control_attitude(&rcdata, &target_attitude); /*锟斤拷锟截革拷锟斤拷欧锟斤拷锟角碉拷目锟斤拷嵌锟斤拷锟斤拷荩锟絫arget_attitude为全锟街憋拷锟斤拷锟斤拷锟斤拷interrupt.c锟叫碉拷锟斤拷锟剿该结构锟藉，循锟斤拷锟斤拷只锟斤拷要锟斤拷锟较讹拷取刷锟铰改结构锟藉即锟斤拷*/
//                printf("L_Y_Value:%d, key1:%d\r\n", rcdata.L_Y_Value, rcdata.botton_1);
            }
        }


//        Bluetooth_Printf("%.2f, %.2f, %.2f\n", currnet_attitude.pitch, currnet_attitude.roll, currnet_attitude.yaw);
//        Bluetooth_Printf("%.2f, %.2f, %.2f, %.2f, %.2f, %.2f\n",imu.accel_x, imu.accel_y, imu.accel_z, imu.gyro_x, imu.gyro_y, imu.gyro_z);

        // 锟斤拷锟斤拷锟斤拷锟斤拷锟竭达拷锟节碉拷锟轿可凤拷锟节此达拷
        // 锟斤拷锟斤拷锟斤拷锟斤拷锟竭达拷锟节碉拷锟轿可凤拷锟节此达拷
        // 锟斤拷锟斤拷锟斤拷锟斤拷锟竭达拷锟节碉拷锟轿可凤拷锟节此达拷
        // adc锟斤拷锟揭诧拷锟斤拷诖舜锟斤拷锟斤拷锟斤拷锟窖癸拷锟斤拷停锟斤拷锟斤拷锟斤拷SYS_STATE_ERROR

        // 锟斤拷锟皆碉拷锟斤拷锟斤拷锟皆硷拷妫�
#if (!PROTOCOL_ENABLE || (PROTOCOL_UART_PORT != PROTOCOL_UART_PORT_2))
        fifo_flag = bluetooth_data_get(fifo_get_data);

        if(fifo_flag)
        {
            // 锟角凤拷锟斤拷锟斤拷锟斤拷模式
            if(memcmp(fifo_get_data, "TEST", 4) == 0)
            {
                Bluetooth_Printf("Enter_Debug_Mode\n");
                system_set_state(SYS_STATE_DEBUG);
            }
            else if(fifo_get_data[0] == 'S')
            {
                Test_Flag ^= 1;
                if(Test_Flag)
                    Bluetooth_Printf("OK!\n");
                else
                    Bluetooth_Printf("NULL!\n");
            }
            else if(fifo_get_data[0] == 'B')
            {
                if(fifo_get_data[1] == '+')
                    Test_PWMB ++;
                else if(fifo_get_data[1] == '-')
                    Test_PWMB --;
            }
            else if(fifo_get_data[0] == 'C')
            {
                if(fifo_get_data[1] == '+')
                    Test_PWMC ++;
                else if(fifo_get_data[1] == '-')
                    Test_PWMC --;
            }
            else if(fifo_get_data[0] == 'A')
            {
                if(fifo_get_data[1] == '+')
                    Test_PWMA ++;
                else if(fifo_get_data[1] == '-')
                    Test_PWMA --;
            }
            else if(fifo_get_data[0] == 'D')
            {
                if(fifo_get_data[1] == '+')
                    Test_PWMD ++;
                else if(fifo_get_data[1] == '-')
                    Test_PWMD --;
            }

//            Bluetooth_Printf("%d\n", Test_Flag);
//            Bluetooth_Printf("A:%d, B:%d, C:%d, D:%d\n", Test_PWMA, Test_PWMB, Test_PWMC, Test_PWMD);
        }
#endif

//        motor_control_stop();

        system_delay_ms(5);


        if (rcdata.L_Y_Value >= 253 &&
            g_sys_status.estop_latched == 0 &&
            g_sys_status.imu_fault == 0 &&
            g_sys_status.tilt_fault == 0)
            if (rcdata.botton_1 == 1)
                system_set_state(SYS_STATE_FLYING);
        break;

    case SYS_STATE_FLYING:
        /*
        锟斤拷锟斤拷状态锟斤拷执锟斤拷锟斤拷态锟斤拷锟斤拷
        锟斤拷枪锟斤拷螅ǚ锟斤拷锟斤拷锟斤拷锟斤拷锟� -> 锟斤拷 ERROR
        锟酵碉拷锟斤拷锟斤拷遥锟斤拷锟脚号讹拷失锟斤拷锟斤拷一锟斤拷锟斤拷锟斤拷 -> 锟斤拷 LANDING
        遥锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷 -> 锟斤拷 READY
        */
//        all_pid_reset();                       //  锟斤拷止锟斤拷锟斤拷锟斤拷pid锟斤拷锟街碉拷锟铰碉拷锟斤拷俣裙锟斤拷锟�
        attitude_get_euler(&current_attitude); //  实时锟斤拷锟斤拷锟斤拷嘶锟斤拷嵌锟�
        if (Tof_GetData(&tofdata) == 0)        //  实时锟斤拷锟斤拷锟斤拷嘶锟斤拷叨锟�
            high = tofdata.dist;
        if (gpio_get_level(NRF_IRQ_PIN) == 0)
        {
            nrf_ret = NRF24_RxPacket(nrf_data_buf);
            if (nrf_ret == 0)
            {
                g_sys_status.nrf24l01_last_tick = g_sys_status.tick;
                RxPacket_to_RCData(nrf_data_buf, &rcdata);
                control_attitude(&rcdata, &target_attitude); /*锟斤拷锟截革拷锟斤拷欧锟斤拷锟角碉拷目锟斤拷嵌锟斤拷锟斤拷荩锟絫arget_attitude为全锟街憋拷锟斤拷锟斤拷锟斤拷interrupt.c锟叫碉拷锟斤拷锟剿该结构锟藉，循锟斤拷锟斤拷只锟斤拷要锟斤拷锟较讹拷取刷锟铰改结构锟藉即锟斤拷*/
            }
        }

        /*--------------------------状态锟叫伙拷--------------------------*/

        if (tofdata.dist <= 120)
        {
            if (rcdata.botton_2 == 1) //  锟斤拷锟斤拷2锟斤拷锟斤拷锟斤拷锟斤拷锟剿伙拷未锟斤拷锟斤拷锟斤拷谢锟斤拷锟斤拷锟阶刺�(锟斤拷锟斤拷)
            {
                system_set_state(SYS_STATE_READY);
            }
        }

        // 锟斤拷枪锟斤拷锟�
        if (system_check_tilt_fault(&current_attitude))
            break;

        //  失控保护
        if (g_sys_status.tick - g_sys_status.nrf24l01_last_tick > 7000 || rcdata.botton_3 == 1) //  锟斤拷锟斤拷5s未锟斤拷锟秸碉拷锟斤拷锟斤拷
        {
            system_set_state(SYS_STATE_LANDING);
        }

        break;

    case SYS_STATE_LANDING:
        attitude_get_euler(&current_attitude);
        if (Tof_GetData(&tofdata) == 0)
            high = tofdata.dist;
        if (system_check_tilt_fault(&current_attitude))
            break;
        if (high < 120)
            system_set_state(SYS_STATE_READY); //  锟斤拷锟斤拷锟缴癸拷
        break;

    case SYS_STATE_ERROR:
        PID_Flag = 0;
        throttle_Flag = 0;
        base_throttle = 0.0f;
        motor_control_stop();
        motor_stop_all();
        break;

    case SYS_STATE_DEBUG:
#if (!PROTOCOL_ENABLE || (PROTOCOL_UART_PORT != PROTOCOL_UART_PORT_2))
        fifo_flag = bluetooth_data_get(fifo_get_data);
//        uart_flag = uart_data_get(uart_get_data);
        if(fifo_flag)
        {
            if(memcmp(fifo_get_data, "PID", 3) == 0)
            {
                if (g_sys_status.estop_latched == 0 &&
                    g_sys_status.imu_fault == 0 &&
                    g_sys_status.tilt_fault == 0)
                {
                    PID_Flag ^= 1;
                    Bluetooth_Printf("PID Opened.");
                }
                else
                {
                    PID_Flag = 0;
                }
            }
            else if(memcmp(fifo_get_data, "Go", 2) == 0)
            {
                if(PID_Flag == 1 &&
                   g_sys_status.estop_latched == 0 &&
                   g_sys_status.imu_fault == 0 &&
                   g_sys_status.tilt_fault == 0)
                {
                    throttle_Flag = 1;
                    Bluetooth_Printf("Ready to go!");
                }
            }
            else
            {
                handle_tuning_command(fifo_get_data, &g_control_sys);

                Bluetooth_Printf("angle.kp:%.2f,\n angle.ki:%.4f,\n angle.kd:%.3f,\n "
                                 "rate.kp:%.2f,\n rate.ki:%.4f,\n rate.kd:%.3f,\n ",
                                  g_control_sys.pid_pitch_angle.kp,
                                  g_control_sys.pid_pitch_angle.ki,
                                  g_control_sys.pid_pitch_angle.kd,
                                  g_control_sys.pid_pitch_rate.kp,
                                  g_control_sys.pid_pitch_rate.ki,
                                  g_control_sys.pid_pitch_rate.kd);
//                Bluetooth_Printf("angle.kp:%.2f,\n angle.ki:%.2f,\n angle.kd:%.2f,\n "
//                                 "rate.kp:%.2f,\n rate.ki:%.2f,\n rate.kd:%.2f,\n ",
//                                  g_control_sys.pid_roll_angle.kp,
//                                  g_control_sys.pid_roll_angle.ki,
//                                  g_control_sys.pid_roll_angle.kd,
//                                  g_control_sys.pid_roll_rate.kp,
//                                  g_control_sys.pid_roll_rate.ki,
//                                  g_control_sys.pid_roll_rate.kd);
            }
        }
#endif


//        if(KEY_LONG_PRESS == key_get_state(KEY_1))
//        {
//            key_clear_state(KEY_1);
//            if(throttle_Flag == 0)
//            {
//                PID_Flag = 1;
//            }
//        }
//        else if(KEY_LONG_PRESS == key_get_state(KEY_2))
//        {
//            key_clear_state(KEY_2);
//
//            if(PID_Flag == 1 && throttle_Flag == 0)
//            {
//                throttle_Flag = 1;
//            }
//        }
//        else if(KEY_LONG_PRESS == key_get_state(KEY_1))
//        {
//            key_clear_state(KEY_1);
//
//            if(PID_Flag == 1 && throttle_Flag >= 0)
//            {
//                PID_Flag = 0;
//            }
//        }

//        Bluetooth_Printf("%.2f, %.2f, %.2f, %.2f\n", currnet_attitude.pitch, currnet_attitude.roll, imu.gyro_y, imu.gyro_x);
//        Uart1_Printf("%.2f, %.2f, %.2f, %.2f\n", flow.x_dot, flow.y_dot, flow.Tar_x_dot, flow.Tar_y_dot);
//        uart_write_string(UART_1, "seekfree");

        if(PID_Flag == 1)
        {
//            printf("%.2f, %.2f, %.2f\n", currnet_attitude.pitch, currnet_attitude.roll, currnet_attitude.yaw);

//            Bluetooth_Printf("%.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %d\n",
//                            imu.gyro_y, imu.gyro_x,
////                            imu.accel_y, imu.accel_x, imu.accel_z,
//                            currnet_attitude.pitch,
//                            currnet_attitude.roll,
//                            currnet_attitude.yaw,
////                            g_control_sys.pid_roll_rate.IOut,
////                            g_control_sys.pid_altitude.Out,
////                            g_control_sys.pid_roll_flow.integral,
////                            g_control_sys.pid_pitch_flow.integral,
////                            imu.gyro_z,
////                            target_x, target_y,
////                            flow.Tar_x_dot, flow.Tar_y_dot,
////                            target_attitude.pitch + 3.5f,
////                            target_attitude.roll + 2.5f,
//                            base_throttle,
////                            altitude_Target,
////                            target_x, target_y,
////                            flow.x_dot, flow.y_dot,
//                            Tof.filter_Dist,
////                            dl1b_distance_mm,
////                            throttle_Flag,
//                            motor_speed.motor1,
//                            motor_speed.motor2,
//                            motor_speed.motor3,
//                            motor_speed.motor4,
////                            height_out,
//                            0
//                           );
        }
        else
        {
            throttle_Flag = 0;
            base_throttle = 0;
        }


        if(altitude_Target < 1000)
        {
            g_control_sys.pid_pitch_rate.integral = 0;
            g_control_sys.pid_pitch_angle.integral = 0;
            g_control_sys.pid_roll_angle.integral = 0;
            g_control_sys.pid_roll_rate.integral = 0;
            g_control_sys.pid_yaw_angle.integral = 0;
            g_control_sys.pid_yaw_rate.integral = 0;
            g_control_sys.pid_altitude.integral = 0;

        }

//        if(throttle_Flag < 5)
//        {
//            g_control_sys.pid_altitude.integral = 0;
//            g_control_sys.pid_pitch_rate.integral = 0;
//            g_control_sys.pid_pitch_angle.integral = 0;
//            g_control_sys.pid_roll_angle.integral = 0;
//            g_control_sys.pid_roll_rate.integral = 0;
//        }


//        if(fabsf(currnet_attitude.roll) >= 40 || fabsf(currnet_attitude.pitch) >= 40 )
//        {
//            PID_Flag = 0;
//        }

        //状态指示
        if(PID_Flag == 1)
        {
            gpio_set_level(P20_3, 1);
        }
        else
        {
            gpio_set_level(P20_3, 0);
        }

        if(throttle_Flag >= 1)
        {
            gpio_set_level(P21_7, 0);
        }


        system_delay_ms(10);

        break;

    default:
        motor_stop_all();
        break;
    }
}

/**
 * @brief 系统状态转锟斤拷
 */
void system_set_state(sys_state_t new_state)
{
    if (g_sys_status.state == new_state)
        return;

#if !PROTOCOL_UART0_BINARY_EN
    printf("System state transition: %d -> %d\r\n", g_sys_status.state, new_state);
#endif

    g_sys_status.state = new_state;
}

/**
 * @brief 锟斤拷取系统状态
 */
sys_state_t system_get_state(void)
{
    return g_sys_status.state;
}

void control_flag_state(void)
{
    static uint16 Tof_Cnt = 0;
    static uint16 Flow_Cnt = 0;
    static uint16 Height_Cnt = 0;

    // 褰撴补闂ㄦ爣蹇楄娓呴櫎鏃讹紝閲嶇疆鎵�鏈夎鏁板櫒
    if(throttle_Flag == 0)
    {
        Tof_Cnt = 0;
        Flow_Cnt = 0;
        Height_Cnt = 0;
        base_throttle = 0;
        return;
    }

    if(throttle_Flag == 1)
    {
        base_throttle += 1;

        if(base_throttle >= g_control_sys.altitude_base_throttle)
        {
            throttle_Flag = 2;
        }
    }
    else if(throttle_Flag == 2)
    {
        Tof_Cnt++;
        if(Tof_Cnt >= 150)
        {
            throttle_Flag = 3;
            Tof_Cnt = 0;
        }
    }
    else if(throttle_Flag == 3)
    {
        Height_Cnt++;
        if(Height_Cnt >= 100)
        {
            altitude_Target += 5;
            if(altitude_Target >= g_control_sys.pid_altitude.Target)
            {
                altitude_Target = g_control_sys.pid_altitude.Target;
                throttle_Flag = 4;
                Height_Cnt = 0;
            }
        }
    }
    else if(throttle_Flag == 4)
    {
        Flow_Cnt++;
        if(Flow_Cnt >= 500)
        {
            throttle_Flag = 5;
            Flow_Cnt = 0;
        }
    }
}


