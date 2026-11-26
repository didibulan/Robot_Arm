//
// Created by didib on 2026/9/6.
//

#include "Arm_task.h"
//todo:master_gravity_sampling.c->p1_limit_from_p3，限制角度测量一下，现在随便给了几个限位
//todo:master_gravity_sampling.c->#define VT03_SKIP_CH0_TRIGGER/VT03_SKIP_CH0_RALEASE (1024)，设置跳过本次检测触发阈值，最好两个阈值中间留一段

//是否开启循环使能
// #define CIRCULAR_ENABLE
//是否开启零点标定
// #define ZERO_POINT_MARK

void App_ArmTask(void const * argument)
{
    (void)argument;

    motor_devices_init();
    master_gravity_sampling_init();
    master_gravity_compensation_init();
    gravity_alg_init();
    //todo:以下功能模块需要完善
    // master_impendance_debug_stream_init();
    // master_referee_comm_init();
    // master_slave_feedback_comm_init();

    const TickType_t xDelay2ms = pdMS_TO_TICKS(2UL);
    TickType_t xLastWakeTime;
    xLastWakeTime = xTaskGetTickCount();

    #ifdef CIRCULAR_ENABLE
    while (1){
        motor_devices_init();
        vTaskDelayUntil(&xLastWakeTime, xDelay2ms);
    }
    #endif
    #ifdef ZERO_POINT_MARK
    motor_devices_motor_dm_zero_point_mark(4);
    while (1){
        motor_devices_init();
        vTaskDelayUntil(&xLastWakeTime, xDelay2ms);
    }
    #endif

    while (1)
    {
        master_devices_service_2ms();

        // for (uint8_t i = 0; i < JOINTNUM; i++)
        // {
        //     Motor_Dm_Mit_Control(motor_devices_motor_dm_instance_s[i], debug_target[i], 0.f, 0.f);
        //     Motor_Dm_Transmit(motor_devices_motor_dm_instance_s[i]);
        // }

        // Motor_Dm_Mit_Control(motor_devices_motor_dm_instance_s[0], 0.f, 0.f, debug_tor);
        // Motor_Dm_FullParam_MIT_Control(motor_devices_motor_dm_instance_s[0], debug_pos, -2.f, 70.f, 2.8f, debug_tor);
        // Motor_Dm_Transmit(motor_devices_motor_dm_instance_s[0]);

        //todo:以下功能模块需要完善
        // master_devices_service_2ms();->重要！
        // master_impedance_debug_stream_service_2ms();
        // master_referee_comm_service_2ms();
        // master_slave_feedback_comm_service_2ms();

        vTaskDelayUntil(&xLastWakeTime, xDelay2ms);
    }
}
