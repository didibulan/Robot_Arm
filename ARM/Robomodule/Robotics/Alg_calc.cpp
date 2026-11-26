//
// Created by didib on 2026/7/11.
//

#include "Alg_calc.h"

static constexpr uint16_t kArmDof = JOINTNUM;

static float mess[7] = {
    0.55587f,
    0.40481f,
    0.312034195216484f,
    0.25853f,
    0.303463630728796f,
    0.129148851052576f,
    0.0f
};

// Link center of mass by link (x,y,z) triplets for C-side structs.
static float RC[21] = {
    -0.015583f, 0.0035851f, 0.059014f,
    8.8284e-06f, 0.059732f, 0.013162f,
    -4.94067280449872e-05f, 0.000618107754894154f, -0.0569244083655136f,
    -4.4573e-05f, -0.020846f, 0.061276f,
    4.47072347273259e-05f, 0.0106265333762646f, -0.058039093425742f,
    3.65813779051871e-06f, -0.0522002856563553f, 0.00271538190875549f,
    0.0f, 0.0f, 0.0f
};
// Matrixf uses row-major storage. For centroid.col(i) to return [x_i,y_i,z_i]^T,
// data must be laid out as:
// row0: x0..x6, row1: y0..y6, row2: z0..z6.
static float RC_matrix_layout[21] = {
    -0.015583f, 8.8284e-06f, -4.94067280449872e-05f, -4.4573e-05f, 4.47072347273259e-05f, 3.65813779051871e-06f, 0.0f,
    0.0035851f, 0.059732f, 0.000618107754894154f, -0.020846f, 0.0106265333762646f, -0.0522002856563553f, 0.0f,
    0.059014f, 0.013162f, -0.0569244083655136f, 0.061276f, -0.058039093425742f, 0.00271538190875549f, 0.0f
};
Matrixf<3, 7> centroid(RC_matrix_layout);

// Inertia tensors for 7 links (row-major 3x3)
static float I_link1[9] = {
    0.00084897f, -4.8549e-05f, 5.183e-05f,
    -4.8549e-05f, 0.00092702f, -7.7211e-05f,
    5.183e-05f, -7.7211e-05f, 0.00036775f
};
static float I_link2[9] = {
    0.00026761f, -2.9167e-09f, -5.7466e-08f,
    -2.9167e-09f, 0.00024352f, -6.0417e-05f,
    -5.7466e-08f, -6.0417e-05f, 0.00023025f
};
static float I_link3[9] = {
    0.000270817089313983f, -6.28738405809649e-07f, -1.04762229912249e-06f,
    -6.28738405809649e-07f, 0.000283116896971494f, 2.13562911570549e-05f,
    -1.04762229912249e-06f, 2.13562911570549e-05f, 8.96381450582965e-05f
};
static float I_link4[9] = {
    0.00012147f, -1.9436e-08f, 4.4498e-08f,
    -1.9436e-08f, 0.00015802f, 2.0932e-05f,
    4.4498e-08f, 2.0932e-05f, 0.00010222f
};
static float I_link5[9] = {
    0.000265750920568124f, 9.18840643468551e-09f, -9.11529256373679e-09f,
    9.18840643468551e-09f, 0.000277437497911395f, 3.15742875158872e-05f,
    -9.11529256373679e-09f, 3.15742875158872e-05f, 8.73234783597573e-05f
};
static float I_link6[9] = {
    4.71332064770301e-05f, 8.71231680097691e-09f, 3.8797320782598e-08f,
    8.71231680097691e-09f, 6.24376210405902e-05f, -3.9431565688434e-06f,
    3.8797320782598e-08f, -3.9431565688434e-06f, 4.34076979852554e-05f
};
static float I_link7[9] = {
    0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f
};

Matrixf<3, 3> I[7] = {
    I_link1,
    I_link2,
    I_link3,
    I_link4,
    I_link5,
    I_link6,
    I_link7
};

// Synced DH + limits + offset with the 7-axis MATLAB table.
robotics::Link links[7] = {
    robotics::Link(0, 0.0f, 0.0f, PI / 2, robotics::R, 0.0f,
                   -3 * PI / 2, PI / 2, mess[0], centroid.col(0), I[0]),
    robotics::Link(0, 0.0f, 0.01899f, -PI / 2, robotics::R, 0.0f,
                   -PI / 2, PI / 2, mess[1], centroid.col(1), I[1]),
    robotics::Link(0, 0.28973f, 0.01285f, -PI / 2, robotics::R, -PI / 2,
                   -PI, PI, mess[2], centroid.col(2), I[2]),
    robotics::Link(0, 0.09489f, 0.0f, PI / 2, robotics::R, -PI / 2,
                   -PI / 2, PI / 2, mess[3], centroid.col(3), I[3]),
    robotics::Link(0, 0.22856f, 0.0f, -PI / 2, robotics::R, 0.0f,
                   -PI, PI, mess[4], centroid.col(4), I[4]),
    robotics::Link(0, 0.0f, 0.0f, PI / 2, robotics::R, 0.0f,
                   -PI / 2, PI / 2, mess[5], centroid.col(5), I[5]),
    robotics::Link(0, 0.08549f, 0.0f, 0.0f, robotics::R, 0.0f,
                   -PI, PI, mess[6], centroid.col(6), I[6]),
};
robotics::Serial_Link<kArmDof> arm_model(links);

static float c_gravity_vec[3] = {0.0f, 0.0f, -9.81f};
static link_c_t c_links[7] = {
    {0.0f, 0.0f, 0.0f, PI / 2, 0.0f, -3 * PI / 2, PI / 2, mess[0], {RC[0], RC[1], RC[2]},
     {I_link1[0], I_link1[1], I_link1[2], I_link1[3], I_link1[4], I_link1[5], I_link1[6], I_link1[7], I_link1[8]}, JOINT_R},
    {0.0f, 0.0f, 0.01899f, -PI / 2, 0.0f, -PI / 2, PI / 2, mess[1], {RC[3], RC[4], RC[5]},
     {I_link2[0], I_link2[1], I_link2[2], I_link2[3], I_link2[4], I_link2[5], I_link2[6], I_link2[7], I_link2[8]}, JOINT_R},
    {0.0f, 0.28973f, 0.01285f, -PI / 2, -PI / 2, -PI, PI, mess[2], {RC[6], RC[7], RC[8]},
     {I_link3[0], I_link3[1], I_link3[2], I_link3[3], I_link3[4], I_link3[5], I_link3[6], I_link3[7], I_link3[8]}, JOINT_R},
    {0.0f, 0.09489f, 0.0f, PI / 2, -PI / 2, -PI / 2, PI / 2, mess[3], {RC[9], RC[10], RC[11]},
     {I_link4[0], I_link4[1], I_link4[2], I_link4[3], I_link4[4], I_link4[5], I_link4[6], I_link4[7], I_link4[8]}, JOINT_R},
    {0.0f, 0.22856f, 0.0f, -PI / 2, 0.0f, -PI, PI, mess[4], {RC[12], RC[13], RC[14]},
     {I_link5[0], I_link5[1], I_link5[2], I_link5[3], I_link5[4], I_link5[5], I_link5[6], I_link5[7], I_link5[8]}, JOINT_R},
    {0.0f, 0.0f, 0.0f, PI / 2, 0.0f, -PI / 2, PI / 2, mess[5], {RC[15], RC[16], RC[17]},
     {I_link6[0], I_link6[1], I_link6[2], I_link6[3], I_link6[4], I_link6[5], I_link6[6], I_link6[7], I_link6[8]}, JOINT_R},
    {0.0f, 0.08549f, 0.0f, 0.0f, 0.0f, -PI, PI, mess[6], {RC[18], RC[19], RC[20]},
     {I_link7[0], I_link7[1], I_link7[2], I_link7[3], I_link7[4], I_link7[5], I_link7[6], I_link7[7], I_link7[8]}, JOINT_R},
};
static serial_link_c_t c_robot_arm = {
    .links = c_links,
    .gravity = c_gravity_vec,
};

void Rne(float* _q,
         float* _qv,
         float* _qa,
         float* _he,
         float* _torque) {
    Matrixf<kArmDof, 1> q = matrixf::zeros<kArmDof, 1>();
    Matrixf<kArmDof, 1> qv = matrixf::zeros<kArmDof, 1>();
    Matrixf<kArmDof, 1> qa = matrixf::zeros<kArmDof, 1>();
    Matrixf<6, 1> he = matrixf::zeros<6, 1>();

    if (_q != NULL) {
        q = _q;
    } else {
        return;
    }
    if (_qv != NULL) qv = _qv;
    if (_qa != NULL) qa = _qa;
    if (_he != NULL) he = _he;
    if (_torque == NULL) return;

    Matrixf<kArmDof, 1> torque = arm_model.rne(q, qv, qa, he);

    for (uint8_t i = 0; i < kArmDof; i++) {
        _torque[i] = torque[i][0];
    }
}

void Target_Remap(float* target) {
    if (!target) return;

    for (uint8_t i = 0; i < kArmDof; i++) {
        if (target[i] < links[i].qmin()) target[i] = links[i].qmin();
        else if (target[i] > links[i].qmax()) target[i] = links[i].qmax();
    }
}

void Impedance_Control(float master_q[6], float master_v[6], float slave_q[6], float slave_v[6], float K[6], float D[6], float* res) {
    for (int i = 0; i < 6; i++) {
        res[i] = K[i] * (master_q[i] - slave_q[i]) + D[i] * (master_v[i] - slave_v[i]);
    }
    return;
}

void Admittance_control(float detected_torque[6], float current_q[6], float current_v[6], float K[6], float D[6], float M[6], float* biased_q) {
    for (int i = 0; i < 6; i++) {
        float a = (detected_torque[i] - K[i] * current_q[i] - D[i] * current_v[i]) / M[i];
        biased_q[i] = current_q[i] + 0.02f * a;
    }
}

void Alg_ModelParitySelfTest(const float *q_set,
                             uint16_t num_samples,
                             float *c_torque_out,
                             float *cpp_torque_out,
                             float *diff_out) {
    if (q_set == NULL || num_samples == 0) return;

    float c_tau[kArmDof] = {0};
    float cpp_tau[kArmDof] = {0};
    for (uint16_t s = 0; s < num_samples; s++) {
        const float *q = &q_set[s * kArmDof];
        robotics_gravity_feedforward(&c_robot_arm, q, c_tau);
        Rne((float *)q, NULL, NULL, NULL, cpp_tau);

        for (uint8_t i = 0; i < kArmDof; i++) {
            if (c_torque_out) c_torque_out[s * kArmDof + i] = c_tau[i];
            if (cpp_torque_out) cpp_torque_out[s * kArmDof + i] = cpp_tau[i];
            if (diff_out) diff_out[s * kArmDof + i] = c_tau[i] - cpp_tau[i];
        }
    }
}
