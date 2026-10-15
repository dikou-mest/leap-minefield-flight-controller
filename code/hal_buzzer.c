#include "hal_buzzer.h"

// 蜂鸣器模式切换(具体见日志)
void mode_change_buzzer(sys_state_t state)
{
    static uint8_t i;
    static sys_state_t last_state = SYS_STATE_INIT;
    if (i == 0)
        g_sys_status.buzzer_last_tick = system_getval_ms();
    i = 1;
    if (state != last_state)
        g_sys_status.buzzer_last_tick = system_getval_ms();
    switch (state)
    {
    case SYS_STATE_INIT:
        if ((g_sys_status.tick - g_sys_status.buzzer_last_tick) < 2000)
            gpio_set_level(BEEP, 0);
        else
            gpio_set_level(BEEP, 1);
        break;

    case SYS_STATE_READY:
        if ((g_sys_status.tick - g_sys_status.buzzer_last_tick) < 1000)
            gpio_set_level(BEEP, 0);
        else if ((g_sys_status.tick - g_sys_status.buzzer_last_tick) >= 1000 && (g_sys_status.tick - g_sys_status.buzzer_last_tick) < 2000)
            gpio_set_level(BEEP, 1);
        else if ((g_sys_status.tick - g_sys_status.buzzer_last_tick) >= 2000 && (g_sys_status.tick - g_sys_status.buzzer_last_tick) < 3000)
            gpio_set_level(BEEP, 0);
        else
            gpio_set_level(BEEP, 1);
        break;

    case SYS_STATE_FLYING:
        if ((g_sys_status.tick - g_sys_status.buzzer_last_tick) < 500)
            gpio_set_level(BEEP, 0);
        else if ((g_sys_status.tick - g_sys_status.buzzer_last_tick) >= 500 && (g_sys_status.tick - g_sys_status.buzzer_last_tick) < 1000)
            gpio_set_level(BEEP, 1);
        else if ((g_sys_status.tick - g_sys_status.buzzer_last_tick) >= 1000 && (g_sys_status.tick - g_sys_status.buzzer_last_tick) < 1500)
            gpio_set_level(BEEP, 0);
        else if ((g_sys_status.tick - g_sys_status.buzzer_last_tick) >= 1500 && (g_sys_status.tick - g_sys_status.buzzer_last_tick) < 2000)
            gpio_set_level(BEEP, 1);
        else if ((g_sys_status.tick - g_sys_status.buzzer_last_tick) >= 2000 && (g_sys_status.tick - g_sys_status.buzzer_last_tick) < 2500)
            gpio_set_level(BEEP, 0);
        else
            gpio_set_level(BEEP, 1);
        break;

    case SYS_STATE_LANDING:
        if ((g_sys_status.tick - g_sys_status.buzzer_last_tick) < 250)
            gpio_set_level(BEEP, 0);
        else if ((g_sys_status.tick - g_sys_status.buzzer_last_tick) >= 250 && (g_sys_status.tick - g_sys_status.buzzer_last_tick) < 1000)
            gpio_set_level(BEEP, 1);
        else if ((g_sys_status.tick - g_sys_status.buzzer_last_tick) >= 1000 && (g_sys_status.tick - g_sys_status.buzzer_last_tick) < 1250)
            gpio_set_level(BEEP, 0);
        else if ((g_sys_status.tick - g_sys_status.buzzer_last_tick) >= 1250 && (g_sys_status.tick - g_sys_status.buzzer_last_tick) < 2000)
            gpio_set_level(BEEP, 1);
        else if ((g_sys_status.tick - g_sys_status.buzzer_last_tick) >= 2000 && (g_sys_status.tick - g_sys_status.buzzer_last_tick) < 2250)
            gpio_set_level(BEEP, 0);
        else
            gpio_set_level(BEEP, 1);
        break;

    case SYS_STATE_ERROR:
        if ((int)((g_sys_status.tick - g_sys_status.buzzer_last_tick) / 250) % 2 == 0)
            gpio_set_level(BEEP, 0);
        else
            gpio_set_level(BEEP, 1);
        break;

    default:
        break;
    }
    last_state = state;
}
