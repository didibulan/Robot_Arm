//
// Created by didib on 2026/9/6.
//

#include "motor_devices.h"

DmMotorInstance_s* motor_devices_motor_dm_instance_s[JOINTNUM] = {NULL};
DmMotorInstance_s* motor_devices_left_motor_dm_instance_s[JOINTNUM] = {NULL};

DmMotorInitConfig_s arm_motor_dm_init_config[JOINTNUM] = {
    [0] = {
        .topic_name = "arm_motor0",
        .type = J4340,
        .control_mode = DM_POSITION,
        .can_config = {
            .fdcan_mode = CAN_STANDARD_MODE,
            .DLC = FDCAN_DLC_BYTES_32,
            .can_number = 2,
            .tx_id = 0x01,
            .rx_id = 0x11,
        },
        .parameters = {
            .pos_max = 3.1415927f,
            .vel_max = 28,
            .tor_max = 10,
            .kd_int = 0.8f,
            .kp_int = 75.f,
            .kd_max = 5.0f,
            .kp_max = 500.0f,
        },
        .velocity_pid_config = {
            .kp = 1.f,
            .ki = 0.02f,
            .kd = 0.001f,
            .kf = 0.f,
            .dead_zone = 0,
            .i_max = 1.0f,
            .out_max = 10.0f,
        },
        .angle_pid_config = {
            .kp = 5.5f,
            .kd = 0.0f,
            .ki = 0.0f,
            .dead_zone = 0.05f,
            .i_max = 3.0f,
            .out_max = 3.0f,
            .angle_max = 6.2831853f,
        }
    },

    [1] = {
        .topic_name = "arm_motor1",
        .type = J4310,
        .control_mode = DM_POSITION,
        .can_config = {
            .fdcan_mode = CAN_STANDARD_MODE,
            .DLC = FDCAN_DLC_BYTES_32,
            .can_number = 2,
            .tx_id = 0x02,
            .rx_id = 0x12,
        },
        .parameters = {
            .pos_max = 3.1415927f,
            .vel_max = 30,
            .tor_max = 10,
            .kd_int = 0.1f,
            .kp_int = 15.f,
            .kd_max = 5.0f,
            .kp_max = 500.0f,
        },
        .velocity_pid_config = {
            .kp = 9.0f,
            .ki = 0.3f,
            .kd = 0.0f,
            .i_max = 4.0f,
            .out_max = 10.0f,
            .i_variable_max = 0,
            .i_variable_min = 0.1f
        },
        .angle_pid_config = {
            .kp = 10,
            .kd = 0.0f,
            .ki = 0.0f,
            .i_max = 3.0f,
            .out_max = ARM_MAX_SPEED,
            .angle_max = 0.0f,
        }
    },

    [2] = {
        .topic_name = "arm_motor2",
        .type = J4310,
        .control_mode = DM_POSITION,
        .can_config = {
            .fdcan_mode = CAN_STANDARD_MODE,
            .DLC = FDCAN_DLC_BYTES_32,
            .can_number = 2,
            .tx_id = 0x03,
            .rx_id = 0x13,
        },
        .parameters = {
            .pos_max = 3.1415927f,
            .vel_max = 20,
            .tor_max = 120,
            .kd_int = 1.05f,
            .kp_int = 45.f,
            .kd_max = 5.0f,
            .kp_max = 500.0f,
        },
        .velocity_pid_config = {
            .kp = 15.0f,
            .ki = 0.4f,
            .kd = 0.0f,
            .i_max = 3.0f,
            .out_max = 10.0f,
            .i_variable_max = 0,
            .i_variable_min = 0.1f
        },
        .angle_pid_config = {
            .kp = 4.5f,
            .kd = 0.0f,
            .ki = 0.0f,
            .i_max = 0.5f,
            .out_max = ARM_MAX_SPEED,
            .angle_max = 0.0f,
        }
    },

    [3] = {
        .topic_name = "arm_motor3",
        .type = J4310,
        .control_mode = DM_POSITION,
        .can_config = {
            .fdcan_mode = CAN_STANDARD_MODE,
            .DLC = FDCAN_DLC_BYTES_32,
            .can_number = 2,
            .tx_id = 0x04,
            .rx_id = 0x14,
        },
        .parameters = {
            .pos_max = 3.1415927f,
            .vel_max = 30,
            .tor_max = 10,
            .kd_int = 0.5f,
            .kp_int = 45.f,
            .kd_max = 5.0f,
            .kp_max = 500.0f,
        },
        .velocity_pid_config = {
            .kp = 0.5f,
            .ki = 0.02f,
            .kd = 0.0f,
            .i_max = 3.0f,
            .out_max = 10.0f,
        },
        .angle_pid_config = {
            .kp = 7.0f,
            .kd = 0.0f,
            .ki = 0.0f,
            .i_max = 0.15f,
            .out_max = ARM_MAX_SPEED,
            .angle_max = PI,
        }
    },

    [4] = {
        .topic_name = "arm_motor4",
        .type = J4310,
        .control_mode = DM_POSITION,
        .can_config = {
            .fdcan_mode = CAN_STANDARD_MODE,
            .DLC = FDCAN_DLC_BYTES_32,
            .can_number = 1,
            .tx_id = 0x05,
            .rx_id = 0x15,
        },
        .parameters = {
            .pos_max = 3.141593f,
            .vel_max = 45,
            .tor_max = 18,
            .kd_int = 0.3f,
            .kp_int = 15.0f,
            .kd_max = 3.0f,
            .kp_max = 500.0f,
        },
        .velocity_pid_config = {
            .kp = 3.7f,
            .ki = 0.15f,
            .kd = 0.0f,
            .i_max = 0.25f,
            .out_max = 10.0f,
        },
        .angle_pid_config = {
            .kp = 6.8f,
            .kd = 0.0f,
            .ki = 0.0f,
            .i_max = 0.0f,
            .out_max = ARM_MAX_SPEED,
            .angle_max = 0.0f,
        }
    },

    [5] = {
        .topic_name = "arm_motor5",
        .type = J4310,
        .control_mode = DM_POSITION,
        .can_config = {
            .fdcan_mode = CAN_STANDARD_MODE,
            .DLC = FDCAN_DLC_BYTES_32,
            .can_number = 1,
            .tx_id = 0x06,
            .rx_id = 0x16,
        },
        .parameters = {
            .pos_max = 3.1415927f,
            .vel_max = 30,
            .tor_max = 10,
            .kd_int = 0.2f,
            .kp_int = 10.f,
            .kd_max = 3.0f,
            .kp_max = 500.0f,
        },
        .velocity_pid_config = {
            .kp = 0.55f,
            .ki = 0.01f,
            .kd = 0.0f,
            .i_max = 3.0f,
            .out_max = 10.0f,
        },
        .angle_pid_config = {
            .kp = 4.5f,
            .kd = 0.0f,
            .ki = 0.0f,
            .i_max = 3.0f,
            .out_max = ARM_MAX_SPEED,
            .angle_max = 0.0f,
        }
    },

    [6] = {
        .topic_name = "arm_motor6",
        .type = J4310,
        .control_mode = DM_POSITION,
        .can_config = {
            .fdcan_mode = CAN_STANDARD_MODE,
            .DLC = FDCAN_DLC_BYTES_32,
            .can_number = 1,
            .tx_id = 0x07,
            .rx_id = 0x17,
        },
        .parameters = {
            .pos_max = 3.141593f,
            .vel_max = 30,
            .tor_max = 10,
            .kd_int = 0.35f,
            .kp_int = 12.f,
            .kd_max = 5.0f,
            .kp_max = 500.0f,
        },
        .velocity_pid_config = {
            .kp = 0.55f,
            .ki = 0.01f,
            .kd = 0.0f,
            .i_max = 3.0f,
            .out_max = 10.0f,
        },
        .angle_pid_config = {
            .kp = 4.5f,
            .kd = 0.0f,
            .ki = 0.0f,
            .i_max = 3.0f,
            .out_max = ARM_MAX_SPEED,
            .angle_max = 0.0f,
        }
    },
};

static void motor_devices_motor_dm_init(void)
{
    while (motor_devices_motor_dm_instance_s[0] == NULL)
        motor_devices_motor_dm_instance_s[0] = Motor_DM_Register(&arm_motor_dm_init_config[1]);
    while (motor_devices_motor_dm_instance_s[1] == NULL)
        motor_devices_motor_dm_instance_s[1] = Motor_DM_Register(&arm_motor_dm_init_config[0]);
    for (uint8_t i = 2; i < JOINTNUM; i++)
    {
        while (motor_devices_motor_dm_instance_s[i] == NULL)
            motor_devices_motor_dm_instance_s[i] = Motor_DM_Register(&arm_motor_dm_init_config[i]);
    }
}

bool motor_devices_motor_dm_enable(DmMotorInstance_s* motor_instance)
{
    uint8_t retry = 0;
    do{
        Motor_Dm_Cmd(motor_instance, DM_CMD_MOTOR_ENABLE);
        Motor_Dm_Transmit(motor_instance);
        osDelay(1);
        if (++retry > 100) return false;
    }while (motor_instance->motor_state == DM_DISABLE);
    return true;
}

void motor_devices_init(void)
{
    motor_devices_motor_dm_init();
    for (uint8_t i = 0; i < JOINTNUM; i++){
        motor_devices_motor_dm_enable(motor_devices_motor_dm_instance_s[i]);
    }
}

bool motor_devices_motor_dm_zero_point_mark(uint8_t idx)
{
    if (idx >= JOINTNUM)
        return false;
    Motor_Dm_Cmd(motor_devices_motor_dm_instance_s[idx],DM_CMD_ZERO_POSITION);
    Motor_Dm_Transmit(motor_devices_motor_dm_instance_s[idx]);
    return true;
}

volatile master_axis_feedback_rad_t g_master_axis_feedback_rad = {0};
volatile master_axis_feedback_rad_t g_master_left_axis_feedback_rad = {0};
void motor_devices_refresh_feedback_rad_service_2ms(void)
{
    //todo:普遍理性而言，应该是sampling包含motor_devices，这样子才比较符合文件目录的层级结构
    for (uint8_t i = 0; i < JOINTNUM; i++)
    {
        g_master_axis_feedback_rad.valid_mask |= (1UL << i);
        // g_master_left_axis_feedback_rad.valid_mask |= (1UL << i);

        g_master_axis_feedback_rad.communication_ok_mask |= (1UL << i);
        // g_master_left_axis_feedback_rad.communication_ok_mask |= (1UL << i);
    }
    g_master_axis_feedback_rad.p0_rad = motor_devices_motor_dm_instance_s[0]->message.position;
    g_master_axis_feedback_rad.p1_rad = motor_devices_motor_dm_instance_s[1]->message.position;
    g_master_axis_feedback_rad.p2_rad = motor_devices_motor_dm_instance_s[2]->message.position;
    g_master_axis_feedback_rad.p3_rad = motor_devices_motor_dm_instance_s[3]->message.position;
    g_master_axis_feedback_rad.p4_rad = motor_devices_motor_dm_instance_s[4]->message.position;
    g_master_axis_feedback_rad.p5_rad = motor_devices_motor_dm_instance_s[5]->message.position;
    g_master_axis_feedback_rad.p6_rad = motor_devices_motor_dm_instance_s[6]->message.position;

    // g_master_left_axis_feedback_rad.p0_rad = motor_devices_left_motor_dm_instance_s[0]->message.position;
    // g_master_left_axis_feedback_rad.p1_rad = motor_devices_left_motor_dm_instance_s[1]->message.position;
    // g_master_left_axis_feedback_rad.p2_rad = motor_devices_left_motor_dm_instance_s[2]->message.position;
    // g_master_left_axis_feedback_rad.p3_rad = motor_devices_left_motor_dm_instance_s[3]->message.position;
    // g_master_left_axis_feedback_rad.p4_rad = motor_devices_left_motor_dm_instance_s[4]->message.position;
    // g_master_left_axis_feedback_rad.p5_rad = motor_devices_left_motor_dm_instance_s[5]->message.position;
    // g_master_left_axis_feedback_rad.p6_rad = motor_devices_left_motor_dm_instance_s[6]->message.position;

    g_master_axis_feedback_rad.update_count++;
    // g_master_left_axis_feedback_rad.update_count++;
}