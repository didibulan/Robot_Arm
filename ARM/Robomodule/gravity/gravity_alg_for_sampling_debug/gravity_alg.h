//
// Created by didib on 2026/10/10.
//

#ifndef MINIARM_TEST_GRAVITY_ALG_H
#define MINIARM_TEST_GRAVITY_ALG_H
#include "c_robotics.h"
#include "math.h"
#include "string.h"
#include "cmsis_os.h"
#include "stdbool.h"
#include "motor_devices.h"

typedef struct
{
    float kg_hold[JOINTNUM];
    float kd_hold[JOINTNUM];
    float bias[JOINTNUM];
    float kp[JOINTNUM];
}Gravity_alg_config;

typedef struct
{
    float kg_hold[JOINTNUM];
    float kd_hold[JOINTNUM];
    float bias[JOINTNUM];
    float kp[JOINTNUM];

    float tau_model[JOINTNUM];
    float tau_cmd[JOINTNUM];
}Gravity_alg_identification;

extern Gravity_alg_identification gravity_alg_identification;

void gravity_alg_init(void);
bool gravity_alg_2ms_service(void);
bool full_gravity_alg_2ms_service(void);
#endif //MINIARM_TEST_GRAVITY_ALG_H