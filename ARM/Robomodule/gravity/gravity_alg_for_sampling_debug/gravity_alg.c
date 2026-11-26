//
// Created by didib on 2026/10/10.
//
#define CAN_TRANSMIT_GRAVITY_ALG
#include "gravity_alg.h"
Gravity_alg_identification gravity_alg_identification = {0};
static serial_link_c_t* Arm = NULL;
static float gravity_soft_start_scale = 0.f;
static const float gravity_soft_start_step = 1.0f / 3000.0f;

float joint_q[JOINTNUM] = {};
float joint_vel[JOINTNUM] = {};
float joint_acc[JOINTNUM] = {};
float joint_torque[JOINTNUM] = {};

static float arm_q[JOINTNUM] = {};
static float arm_q_v[JOINTNUM] = {};
static float arm_q_acc[JOINTNUM] = {};

//位置符号调整（用于确定z输出轴方向是否跟实际电机安装方向相反）
static const float gravity_joint_sign[JOINTNUM] = {-1.f, 1.f, 1.f, 1.f,
                                                    1.f, 1.f, 1.f, };
static Gravity_alg_config gravity_alg_config = {
    .kg_hold = {0.f, 1.f, 1.5f, 1.7f, 0.1f, 0.5f, 0.f},
    .kd_hold = {0.f, 0.f, 0.02f, 0.02f, 0.01f, 0.01f, 0.f},
    .bias = {-9.790150745e-03f, -2.157904959e-01f, 2.175223121e-01f,
                2.865233087e-01f, -1.180206897e-01f, 0.1f, 0.f},
    .kp = {0.f, 0.f, 0.f, 0.f, 0.f, 0.f ,0.f},
};

static const link_c_t_init linkInit = {
    .offset = {0, 0.3018f, -PI/2, -PI/2, 0, 0, 0},
    .q_min = {-3*PI/2, -PI/2,  -PI, -PI, -PI, -PI/2, -PI},
    .q_max = {PI/2, PI/2, PI, PI, PI, PI/2, PI},
    .mess = {
        5.558700000e-01f,
        4.127684146e-01f,
        3.429177505e-01f,
        2.453430368e-01f,
        2.979998345e-01f,
        1.236850548e-01f,
        0.000000000e+00f,
    },

    .DH_form = {
        {0.0f, 0.0f, 0.0f, PI/2},
        {0.0f, 0.0f, 0.01899f, -PI/2},
        {0.0f, 0.28973f, 0.01285f, -PI/2},

        {0.0f, 0.09489f, 0.0f, PI / 2},
        {0.0f, 0.22856f, 0.0f, -PI / 2},
        {0.0f, 0.0f, 0.0f, PI / 2},

        {0.0f, 0.08549f, 0.0f, 0.0f},
    },
    .centroid = {
        {-1.558300000e-02f, 3.585100000e-03f, 5.901400000e-02f},
        {2.600038330e-02f, 5.858033237e-02f, 1.279987884e-02f},
        {1.360817395e-01f, 6.928608379e-04f, -3.714806552e-02f},
        {-1.557342238e-03f, -5.781373632e-03f, -6.089312708e-02f},
        {-2.120860370e-02f, 7.918556231e-03f, -6.481080899e-02f},

        {3.65813779051871e-06f, -0.0522002856563553f, 0.00271538190875549f},
        {0.0f, 0.0f, 0.0f},
    },
    .inertia = {
       {8.489700000e-04f, -4.854900000e-05f, 5.183000000e-05f, -4.854900000e-05f, 9.270200000e-04f, -7.721100000e-05f, 5.183000000e-05f, -7.721100000e-05f, 3.677500000e-04f},
        {2.676100000e-04f, -2.916700000e-09f, -5.746600000e-08f, -2.916700000e-09f, 2.435200000e-04f, -6.041700000e-05f, -5.746600000e-08f, -6.041700000e-05f, 2.302500000e-04f},
        {2.708170893e-04f, -6.287384058e-07f, -1.047622299e-06f, -6.287384058e-07f, 2.831168970e-04f, 2.135629116e-05f, -1.047622299e-06f, 2.135629116e-05f, 8.963814506e-05f},
        {1.214700000e-04f, -1.943600000e-08f, 4.449800000e-08f, -1.943600000e-08f, 1.580200000e-04f, 2.093200000e-05f, 4.449800000e-08f, 2.093200000e-05f, 1.022200000e-04f},
        {2.657509206e-04f, 9.188406435e-09f, -9.115292564e-09f, 9.188406435e-09f, 2.774374979e-04f, 3.157428752e-05f, -9.115292564e-09f, 3.157428752e-05f, 8.732347836e-05f},
        {4.713320648e-05f, 8.712316801e-09f, 3.879732078e-08f, 8.712316801e-09f, 6.243762104e-05f, -3.943156569e-06f, 3.879732078e-08f, -3.943156569e-06f, 4.340769799e-05f},
        {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f},
    },
    .gravity = {0, 0, -9.81f},

    .type = {JOINT_R,JOINT_R,JOINT_R,
                JOINT_R,JOINT_R,JOINT_R,
                JOINT_R},
};
static bool Register_Gravity_alg(Gravity_alg_config* config)
{
    if (config == NULL)
        return false;

    for (uint8_t i = 0; i < JOINTNUM; i++)
    {
        gravity_alg_identification.kg_hold[i] = config->kg_hold[i];
        gravity_alg_identification.kd_hold[i] = config->kd_hold[i];
        gravity_alg_identification.bias[i] = config->bias[i];
        gravity_alg_identification.kp[i] = config->kp[i];
    }return true;
}


void gravity_alg_init(void)
{
    Register_Gravity_alg(&gravity_alg_config);
    Arm = Arm_Register(&linkInit);
}
bool gravity_alg_2ms_service(void)
{
    if (Arm == NULL)
        return false;
    for (uint8_t i = 0; i < JOINTNUM; i++)
    {
        arm_q[i] = motor_devices_motor_dm_instance_s[i]->message.out_position * gravity_joint_sign[i];
        arm_q_v[i] = motor_devices_motor_dm_instance_s[i]->message.out_velocity * gravity_joint_sign[i];
    }

    if (gravity_soft_start_scale < 1.0f)
    {
        gravity_soft_start_scale += gravity_soft_start_step;
        if (gravity_soft_start_scale > 1.f)
            gravity_soft_start_scale = 1.f;
    }

    robotics_gravity_feedforward(Arm, arm_q, gravity_alg_identification.tau_model);
    for (uint8_t i = 0; i < JOINTNUM; i++)
    {
        float tau_raw = gravity_alg_identification.tau_model[i] * gravity_alg_identification.kg_hold[i]
                        + gravity_alg_identification.bias[i] - gravity_alg_identification.kd_hold[i] * arm_q_v[i];

        gravity_alg_identification.tau_cmd[i] = (tau_raw * gravity_soft_start_scale) * gravity_joint_sign[i];
    }
    return true;
}

bool full_gravity_alg_2ms_service(void)
{
    if (gravity_alg_2ms_service() == false)
        return false;
    for (uint8_t i = 0; i < JOINTNUM; i++)
    {
        Motor_Dm_FullParam_MIT_Control(motor_devices_motor_dm_instance_s[i],
                               0.f, 0.0f, 0.f, 0.f,
                               gravity_alg_identification.tau_cmd[i]);

        #ifdef CAN_TRANSMIT_GRAVITY_ALG
        if (Motor_Dm_Transmit(motor_devices_motor_dm_instance_s[i]) == false)
            return false;
        #endif
    }
    return true;
}
