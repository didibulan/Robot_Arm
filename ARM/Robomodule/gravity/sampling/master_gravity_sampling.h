//
// Created by didib on 2026/9/6.
//

#ifndef MINIARM_TEST_MASTER_GRAVITY_SAMPLING_H
#define MINIARM_TEST_MASTER_GRAVITY_SAMPLING_H
#include "robot_config.h"
#include "stdbool.h"
#include "motor_devices.h"
#include "referee_devices.h"
#include "joint_trajectory.h"
#include "gravity_alg.h"

#define PI 3.14159265358979323846f
#define CURRENT_ENTRY_TOLERANCE_RAD 0.001745329f

typedef enum {
    SAMPLE_FAULT_NONE = 0,
    SAMPLE_FAULT_FEEDBACK = 1,
    SAMPLE_FAULT_CURRENT_RANGE = 2,
    SAMPLE_FAULT_TARGET_RANGE = 3,
    SAMPLE_FAULT_WAIT_BAD = 4,
    SAMPLE_FAULT_TRAJECTORY = 5,
    SAMPLE_FAULT_COLLISION = 6
} sample_fault_e;

typedef struct {
    float p0;
    float p1;
    float p2;
    float p3;
    float p4;
    float p5;
    float p6;
} sample_pose_rad_t;

//采样状态机
typedef enum {
    MASTER_GRAVITY_STATE_IDLE = 0,
    MASTER_GRAVITY_STATE_ARM,
    MASTER_GRAVITY_STATE_MOVE,
    MASTER_GRAVITY_STATE_WAIT_STABLE,
    MASTER_GRAVITY_STATE_SAMPLE,
    MASTER_GRAVITY_STATE_NEXT,
    MASTER_GRAVITY_STATE_DONE,
    MASTER_GRAVITY_STATE_FAULT
} master_gravity_sample_state_e;

typedef enum {
    MASTER_GRAVITY_SAMPLE_ARM_NONE = 0,
    MASTER_GRAVITY_SAMPLE_ARM_RIGHT,
    MASTER_GRAVITY_SAMPLE_ARM_LEFT
} master_gravity_sample_arm_e;

typedef struct
{
    volatile uint32_t loop_count;
    volatile uint32_t seq;
    volatile uint16_t pair_id;
    volatile uint16_t requested_points;
    volatile uint16_t start_pair_id;
    volatile uint32_t start_seq;
    volatile uint8_t state;
    volatile uint8_t pass;
    volatile uint8_t start_pass_reverse;
    volatile uint8_t last_fault;
    volatile uint8_t active;
    volatile uint8_t active_arm;
    volatile float target_rad[JOINTNUM - 1];
    volatile float feedback_rad[JOINTNUM - 1];
    volatile float r1_phase_rad;
    volatile float err_max_deg;
    volatile float qdot_max_rad_s;
    volatile uint32_t stable_ticks;
    volatile uint32_t uart_tx_count;
    volatile uint32_t uart_tx_fail_count;
    volatile uint32_t wait_bad_count;
    volatile uint32_t skipped_point_count;
    volatile uint32_t rc_ch4_skip_trigger_count;
    volatile uint32_t rc_safe_mode_count;
    volatile uint32_t control_apply_count;
    volatile uint32_t yaw_control_tx_count;
    volatile uint32_t yaw_control_tx_fail_count;
    volatile uint32_t dm_control_service_count[JOINTNUM];
    volatile int16_t yaw_target_current;
    volatile int16_t yaw_speed_rpm;
    volatile int16_t yaw_feedback_current;
    volatile float yaw_target_rpm;
    volatile float yaw_error_deg;
    volatile float yaw_pid_current;
    volatile float yaw_static_current;
    volatile float dm_target_angle[JOINTNUM];
    volatile float dm_kp[JOINTNUM];
    volatile float dm_kd[JOINTNUM];
    volatile int16_t rc_ch4;
    volatile uint8_t rc_s0;
    volatile uint8_t rc_s1;
    volatile uint8_t vt03_swmode;
    volatile uint16_t vt03_ch[4];
}master_gravity_sample_debug_t;

bool debug_dm_motor_mit_mode(float debug_target[JOINTNUM]);
void apply_motor_control(const float command_rad[JOINTNUM]);
void master_gravity_sampling_init(void);
bool master_gravity_sampling_service_2ms(void);
master_gravity_sample_arm_e master_gravity_sample_arm_get(void);
#endif //MINIARM_TEST_MASTER_GRAVITY_SAMPLING_H
