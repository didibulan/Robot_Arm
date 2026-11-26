//
// Created by didib on 2026/10/4.
//

#include "master_devices.h"
#define CAN_TRANSMIT
volatile master_devices_debug_t g_master_devices_debug = {0};
volatile uint8_t gravity_compensation_zero_mit_mode_select = 0;

static void master_devices_zero_mit_mode(void)
{
    motor_devices_init();
}

static void gravity_compensation_zero_mit_mode_select_update(void)
{
    // if (vt03_rx_message.wheel - 1024 < -300)
    //     (gravity_compensation_zero_mit_mode_select == 0U) ? (gravity_compensation_zero_mit_mode_select = 1U) : (gravity_compensation_zero_mit_mode_select = 0U);
}

void master_devices_service_2ms(void)
{
    g_master_devices_debug.service_count++;
    motor_devices_refresh_feedback_rad_service_2ms();
    //todo：debus不知道有没有需要嘞
    //todo:执行can总线恢复机制

    if (master_gravity_sampling_service_2ms())
        //todo:双臂记得补安全模式
        return;
    if (vt03_rx_message.mode_sw == 0U)
    {
        gravity_compensation_zero_mit_mode_select_update();
        if (gravity_compensation_zero_mit_mode_select == 1U){
            full_gravity_alg_2ms_service();
            return;
        }
        //退出补偿，进入zeroMIT模式
        master_devices_zero_mit_mode();
        return;
    }

    master_devices_zero_mit_mode();
}