//
// Created by didib on 2026/9/6.
//

#ifndef MINIARM_TEST_MOTOR_DEVICES_H
#define MINIARM_TEST_MOTOR_DEVICES_H
#include <robot_config.h>

#include "dev_motor_dm.h"
#include "robot_config.h"
#define ARM_MAX_SPEED 2.8f
#define PI 3.14159265358979f

#define MASTER_AXIS_VALID_P0 (1UL << 0)
#define MASTER_AXIS_VALID_P1 (1UL << 1)
#define MASTER_AXIS_VALID_P2 (1UL << 2)
#define MASTER_AXIS_VALID_P3 (1UL << 3)
#define MASTER_AXIS_VALID_P4 (1UL << 4)
#define MASTER_AXIS_VALID_P5 (1UL << 5)
// #define MASTER_AXIS_VALID_P6 (1UL << 6)

typedef enum {
    MASTER_DM_P0 = 0,
    MASTER_DM_P1,
    MASTER_DM_P2,
    MASTER_DM_P3,
    MASTER_DM_P4,
    // MASTER_DM_P5,
    MASTER_DM_COUNT
} master_dm_axis_e;

typedef struct {
    volatile float p0_rad;
    volatile float p1_rad;
    volatile float p2_rad;
    volatile float p3_rad;
    volatile float p4_rad;
    volatile float p5_rad;
    // volatile float p6_rad;
    volatile uint32_t valid_mask;
    /* Current per-axis communication health, bit order p0, p1, p2, p3, p4, p5, p6 */
    volatile uint32_t communication_ok_mask;
    volatile uint32_t update_count;
} master_axis_feedback_rad_t;

extern volatile master_axis_feedback_rad_t g_master_axis_feedback_rad;
extern volatile master_axis_feedback_rad_t g_master_left_axis_feedback_rad;
extern DmMotorInstance_s* motor_devices_motor_dm_instance_s[JOINTNUM];
extern DmMotorInstance_s* motor_devices_left_motor_dm_instance_s[JOINTNUM];
// extern damiao_motor_t g_master_dm_motors[MASTER_DM_COUNT];
// extern damiao_motor_t g_master_left_dm_motors[MASTER_DM_COUNT];

void motor_devices_init(void);
bool motor_devices_motor_dm_enable(DmMotorInstance_s* motor_instance);
bool motor_devices_motor_dm_zero_point_mark(uint8_t idx);
void motor_devices_refresh_feedback_rad_service_2ms(void);
#endif //MINIARM_TEST_MOTOR_DEVICES_H