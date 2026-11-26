//
// Created by didib on 2026/9/6.
//
/**
  ******************************************************************************
  * @file    master_gravity_sampling.c
  * @brief   USART3 配置
  * @note    USART3 通信参数:
  *            BaudRate   = 100000
  *            WordLength = 9B (8 Data + 1 Parity)
  *            Parity     = Even
  *            StopBits   = 2
  *            Mode       = TX_RX
  *            OverSample = 16
  *            FIFO       = Disable
  ******************************************************************************
  */
#include "master_gravity_sampling.h"
#include <sys/types.h>
#define CAN_TRANSMIT_MASTER_GRAVITY_SAMPLING

#define DEG_TO_RAD (0.01745329251994329577f)
#define RAD_TO_DEG (57.29577951308232f)
//skip通道检测
#define VT03_SKIP_CH0_TRIGGER (400)
#define VT03_SKIP_CH0_RALEASE (200)
#define SAMPLE_VERIFY_POINT 50U
#define SAMPLE_DEFAULT_POINTS 50U
#define SAMPLE_MAX_POINTS 880U

//todo:master_gravity_sampling.c->YAW_DOWNHILL_RAD_LEFT数值调整
//todo:注意遥控器协议数据打包，当前使用dr16遥控器格式打包，但是逻辑用的是vt03

#define YAW_DOWNHILL_RAD_LEFT (1.57f)
#define YAW_DOWNHILL_RAD_RIGHT (1.57f)
#define YAW_SLOPE_RAD (0.f)
#define SAMPLE_DT_S (0.002f)//时间步长
#define SEGMENT_MIN_TIME_S 0.375f
#define SEGMENT_PADDING_TIME_S 0.125f//缓冲时间
#define SEGMENT_MAX_TIME_S 8.0f
#define SEGMENT_SPEED_SCALE 1.5f//动作组加速
#define SAMPLE_Q_FIELD_COUNT 7U
#define STABLE_ERR_MAX_DEG 3.0f
#define STABLE_QDOT_MAX_RAD_S 0.5f
#define STABLE_REQUIRED_TICKS 200U
#define WAIT_STABLE_TIMEOUT_TICKS 3000U
#define SAMPLE_AVG_FRAMES 32U

/* The seventh URDF link is the tool axis and is intentionally excluded from
 * gravity identification and this self-collision approximation. */
#define COLLISION_LINK_COUNT 7U /* base_link + Link1..Link6 */
#define COLLISION_PATH_SAMPLES 24U
#define COLLISION_MARGIN_M 0.010f
#define COLLISION_EPSILON 1.0e-8f

VT03_Rx_Message_t vt03_rx_message = {};
static uint8_t vt03_ch0_skip_latched = 0U;
volatile master_gravity_sample_debug_t g_master_gravity_sample_debug = {0};
static joint_trajectory_t s_traj;

typedef struct {
    float x;
    float y;
    float z;
} collision_vec3_t;

typedef struct {
    float r[3][3];
    collision_vec3_t p;
} collision_tf_t;

typedef struct {
    collision_vec3_t a;
    collision_vec3_t b;
    float radius;
} collision_capsule_model_t;

/* Capsule endpoints/radii are conservative fits of the URDF collision meshes.
 * They are kept in the corresponding link frames from the supplied URDF. */
static const collision_capsule_model_t k_collision_model[COLLISION_LINK_COUNT] = {
    {{ 0.0000f,  0.0000f,  0.0000f}, { 0.0000f,  0.0000f,  0.0210f}, 0.060f}, /* base */
    {{-0.0069f, -0.0028f, -0.0051f}, {-0.0069f, -0.0028f,  0.1289f}, 0.055f}, /* Link1 */
    {{ 0.0000f, -0.0195f,  0.0232f}, { 0.0000f,  0.1250f,  0.0232f}, 0.050f}, /* Link2 */
    {{-0.0003f,  0.0012f, -0.1840f}, {-0.0003f,  0.0012f,  0.0285f}, 0.047f}, /* Link3 */
    {{-0.0000f, -0.0157f,  0.0286f}, {-0.0000f, -0.0157f,  0.1043f}, 0.052f}, /* Link4 */
    {{-0.0000f,  0.0095f, -0.1843f}, {-0.0000f,  0.0095f,  0.0302f}, 0.047f}, /* Link5 */
    {{-0.0000f, -0.0864f,  0.0039f}, {-0.0000f,  0.0189f,  0.0039f}, 0.060f}  /* Link6 */
};

/* URDF joint origins/axes for Link1..Link6. Link7/tool is excluded. */
static const collision_vec3_t k_collision_joint_xyz[MASTER_DM_COUNT] = {
    { 0.000000f,  0.000000f,  0.022100f},
    { 0.000000f,  0.024900f,  0.098400f},
    { 0.000108f,  0.290000f,  0.027900f},
    { 0.000000f,  0.000000f,  0.000000f},
    {-0.000135f,-0.215240f,  0.056259f},
    { 0.000000f,-0.000200f,-0.000010f}
};

static const collision_vec3_t k_collision_joint_rpy[MASTER_DM_COUNT] = {
    { 0.000000f,  0.000000f,-1.570800f},
    { 1.570796f,  0.000000f, 0.000000f},
    { 0.000000f, 1.570796f, 1.570796f},
    { 0.000000f,-1.570796f,-1.570796f},
    { 1.570796f, 0.000000f, 0.000000f},
    {-1.570796f, 0.000000f, 0.000000f}
};

static const collision_vec3_t k_collision_joint_axis[MASTER_DM_COUNT] = {
    { 0.000000f, 0.000000f, 1.000000f},
    { 0.000000f, 0.000000f, 1.000000f},
    { 0.000000f,-0.000373f,-1.000000f},
    { 0.000373f, 0.052352f,-0.998629f},
    {-0.000020f, 0.052352f,-0.998629f},
    { 0.000373f, 0.052352f,-0.998629f}
};

static float s_command_rad[JOINTNUM] = {0};
volatile uint8_t g_master_gravity_sample_hold_after_done = 1U;
static uint16_t s_pair_id = 0U;
static float s_last_feedback_rad[JOINTNUM] = {0};
//todo：这个可以作为轨迹规划的target进行整合吗？
static float s_target_rad[JOINTNUM] = {0};
static float s_sample_q_sum[SAMPLE_Q_FIELD_COUNT] = {0};
static float s_sample_cmd_sum[JOINTNUM] = {0};
static float s_sample_tau_sum[JOINTNUM] = {0};
static uint32_t s_sample_count = 0U;
static uint32_t s_seq = 0U;
static uint8_t s_pass_reverse = 0U;
static uint16_t s_requested_points = SAMPLE_DEFAULT_POINTS;
static uint8_t s_can_recovery_paused = 0U;
volatile uint16_t g_master_gravity_sample_requested_points = SAMPLE_DEFAULT_POINTS;
volatile uint16_t g_master_left_gravity_sample_requested_points = SAMPLE_DEFAULT_POINTS;
static uint32_t s_wait_ticks = 0U;
static uint32_t s_stable_ticks = 0U;
static float s_end_effector_hold_rad = 0.f;
static uint8_t s_last_path_collision = 0U;

//采样状态
static master_gravity_sample_state_e s_state = MASTER_GRAVITY_STATE_IDLE;
static master_gravity_sample_arm_e s_active_arm = MASTER_GRAVITY_SAMPLE_ARM_NONE;//暂时用不到

volatile uint16_t g_master_gravity_sample_start_pair_id = 0U;
volatile uint16_t g_master_left_gravity_sample_start_pair_id = 0U;

volatile uint16_t g_master_gravity_sample_start_pass_reverse = 0U;
volatile uint16_t g_master_left_gravity_sample_start_pass_reverse = 0U;

volatile uint16_t g_master_gravity_sample_start_seq = 0U;
volatile uint16_t g_master_left_gravity_sample_start_seq = 0U;

static const float k_axis_min_rad[JOINTNUM] = {
    -PI, -PI/2, -PI, -PI, -PI, -PI/2, -PI,
};
static const float k_axis_max_rad[JOINTNUM] = {
    PI, PI/2, PI, PI, PI, PI/2, PI,
};
static const float k_axis_physical_min_rad[JOINTNUM] = {
    -PI, -PI/2, -PI, -PI, -PI, -PI/2, -PI,
};
static const float k_axis_physical_max_rad[JOINTNUM] = {
    PI, PI/2, PI, PI, PI, PI/2, PI,
};
static const float k_axis_speed_deg_s[JOINTNUM] = {
    30.f, 15.f, 30.f, 30.f, 30.f, 30.f, 30.f
};
static float get_axis_min_red(const uint8_t idx){
    return k_axis_min_rad[idx];
}
static float get_axis_max_red(const uint8_t idx){
    return k_axis_max_rad[idx];
}
static float get_axis_physical_min_red(const uint8_t idx){
    return k_axis_physical_min_rad[idx];
}
static float get_axis_physical_max_red(const uint8_t idx){
    return k_axis_physical_max_rad[idx];
}

static float master_gravity_sample_clampf(float x, float min, float max);

static collision_vec3_t collision_vec_add(collision_vec3_t a, collision_vec3_t b)
{
    collision_vec3_t out = {a.x + b.x, a.y + b.y, a.z + b.z};
    return out;
}

static collision_vec3_t collision_vec_sub(collision_vec3_t a, collision_vec3_t b)
{
    collision_vec3_t out = {a.x - b.x, a.y - b.y, a.z - b.z};
    return out;
}

static collision_vec3_t collision_vec_scale(collision_vec3_t a, float scale)
{
    collision_vec3_t out = {a.x * scale, a.y * scale, a.z * scale};
    return out;
}

static float collision_vec_dot(collision_vec3_t a, collision_vec3_t b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static float collision_vec_norm_sq(collision_vec3_t a)
{
    return collision_vec_dot(a, a);
}

static collision_vec3_t collision_vec_normalize(collision_vec3_t a)
{
    float norm_sq = collision_vec_norm_sq(a);
    if (norm_sq <= COLLISION_EPSILON)
    {
        collision_vec3_t zero = {0.0f, 0.0f, 0.0f};
        return zero;
    }
    return collision_vec_scale(a, 1.0f / sqrtf(norm_sq));
}

static void collision_mat_identity(float r[3][3])
{
    memset(r, 0, sizeof(float) * 9U);
    r[0][0] = 1.0f;
    r[1][1] = 1.0f;
    r[2][2] = 1.0f;
}

static void collision_mat_mul(float out[3][3], const float a[3][3], const float b[3][3])
{
    float tmp[3][3];
    for (uint8_t i = 0U; i < 3U; i++)
    {
        for (uint8_t j = 0U; j < 3U; j++)
        {
            tmp[i][j] = 0.0f;
            for (uint8_t k = 0U; k < 3U; k++)
                tmp[i][j] += a[i][k] * b[k][j];
        }
    }
    memcpy(out, tmp, sizeof(tmp));
}

static collision_vec3_t collision_mat_vec(const float r[3][3], collision_vec3_t v)
{
    collision_vec3_t out = {
        r[0][0] * v.x + r[0][1] * v.y + r[0][2] * v.z,
        r[1][0] * v.x + r[1][1] * v.y + r[1][2] * v.z,
        r[2][0] * v.x + r[2][1] * v.y + r[2][2] * v.z
    };
    return out;
}

static void collision_rpy_matrix(collision_vec3_t rpy, float out[3][3])
{
    float cr = cosf(rpy.x);
    float sr = sinf(rpy.x);
    float cp = cosf(rpy.y);
    float sp = sinf(rpy.y);
    float cy = cosf(rpy.z);
    float sy = sinf(rpy.z);

    /* URDF fixed-axis RPY: Rz(yaw) * Ry(pitch) * Rx(roll). */
    out[0][0] = cy * cp;
    out[0][1] = cy * sp * sr - sy * cr;
    out[0][2] = cy * sp * cr + sy * sr;
    out[1][0] = sy * cp;
    out[1][1] = sy * sp * sr + cy * cr;
    out[1][2] = sy * sp * cr - cy * sr;
    out[2][0] = -sp;
    out[2][1] = cp * sr;
    out[2][2] = cp * cr;
}

static void collision_axis_angle_matrix(collision_vec3_t axis, float angle, float out[3][3])
{
    axis = collision_vec_normalize(axis);
    float x = axis.x;
    float y = axis.y;
    float z = axis.z;
    float c = cosf(angle);
    float s = sinf(angle);
    float t = 1.0f - c;

    out[0][0] = t * x * x + c;
    out[0][1] = t * x * y - s * z;
    out[0][2] = t * x * z + s * y;
    out[1][0] = t * x * y + s * z;
    out[1][1] = t * y * y + c;
    out[1][2] = t * y * z - s * x;
    out[2][0] = t * x * z - s * y;
    out[2][1] = t * y * z + s * x;
    out[2][2] = t * z * z + c;
}

static collision_tf_t collision_tf_mul(collision_tf_t parent, collision_tf_t local)
{
    collision_tf_t out;
    collision_mat_mul(out.r, parent.r, local.r);
    out.p = collision_vec_add(parent.p, collision_mat_vec(parent.r, local.p));
    return out;
}

static collision_vec3_t collision_tf_point(collision_tf_t tf, collision_vec3_t point)
{
    return collision_vec_add(tf.p, collision_mat_vec(tf.r, point));
}

static void collision_build_link_frames(const float q[JOINTNUM], collision_tf_t frames[COLLISION_LINK_COUNT])
{
    collision_mat_identity(frames[0].r);
    frames[0].p.x = 0.0f;
    frames[0].p.y = 0.0f;
    frames[0].p.z = 0.0f;

    for (uint8_t i = 0U; i < MASTER_DM_COUNT; i++)
    {
        collision_tf_t origin;
        collision_tf_t joint_rotation;
        collision_rpy_matrix(k_collision_joint_rpy[i], origin.r);
        collision_axis_angle_matrix(k_collision_joint_axis[i], q[i], joint_rotation.r);
        collision_mat_mul(origin.r, origin.r, joint_rotation.r);
        origin.p = k_collision_joint_xyz[i];
        frames[i + 1U] = collision_tf_mul(frames[i], origin);
    }
}

/* Squared distance between two line segments. */
static float collision_segment_distance_sq(collision_vec3_t p1,
                                           collision_vec3_t q1,
                                           collision_vec3_t p2,
                                           collision_vec3_t q2)
{
    collision_vec3_t d1 = collision_vec_sub(q1, p1);
    collision_vec3_t d2 = collision_vec_sub(q2, p2);
    collision_vec3_t r = collision_vec_sub(p1, p2);
    float a = collision_vec_dot(d1, d1);
    float e = collision_vec_dot(d2, d2);
    float f = collision_vec_dot(d2, r);
    float s;
    float t;

    if (a <= COLLISION_EPSILON && e <= COLLISION_EPSILON)
        return collision_vec_norm_sq(r);

    if (a <= COLLISION_EPSILON)
    {
        s = 0.0f;
        t = master_gravity_sample_clampf(f / e, 0.0f, 1.0f);
    }
    else
    {
        float c = collision_vec_dot(d1, r);
        if (e <= COLLISION_EPSILON)
        {
            t = 0.0f;
            s = master_gravity_sample_clampf(-c / a, 0.0f, 1.0f);
        }
        else
        {
            float b = collision_vec_dot(d1, d2);
            float denom = a * e - b * b;
            if (denom > COLLISION_EPSILON)
                s = master_gravity_sample_clampf((b * f - c * e) / denom, 0.0f, 1.0f);
            else
                s = 0.0f;

            t = (b * s + f) / e;
            if (t < 0.0f)
            {
                t = 0.0f;
                s = master_gravity_sample_clampf(-c / a, 0.0f, 1.0f);
            }
            else if (t > 1.0f)
            {
                t = 1.0f;
                s = master_gravity_sample_clampf((b - c) / a, 0.0f, 1.0f);
            }
        }
    }

    collision_vec3_t delta = collision_vec_sub(
        collision_vec_add(p1, collision_vec_scale(d1, s)),
        collision_vec_add(p2, collision_vec_scale(d2, t)));
    return collision_vec_norm_sq(delta);
}

static bool collision_configuration_is_safe(const float q[JOINTNUM])
{
    collision_tf_t frames[COLLISION_LINK_COUNT];
    collision_vec3_t segment_a[COLLISION_LINK_COUNT];
    collision_vec3_t segment_b[COLLISION_LINK_COUNT];
    collision_build_link_frames(q, frames);

    for (uint8_t i = 0U; i < COLLISION_LINK_COUNT; i++)
    {
        segment_a[i] = collision_tf_point(frames[i], k_collision_model[i].a);
        segment_b[i] = collision_tf_point(frames[i], k_collision_model[i].b);
    }

    for (uint8_t i = 0U; i < COLLISION_LINK_COUNT; i++)
    {
        for (uint8_t j = (uint8_t)(i + 1U); j < COLLISION_LINK_COUNT; j++)
        {
            /* Adjacent and one-link-separated bodies share conservative
             * joint envelopes in this capsule approximation. Their mesh
             * collision is handled by the actual joint/limit constraints;
             * only genuinely non-neighboring bodies are tested here. */
            if ((j - i) <= 2U)
                continue;

            float radius = k_collision_model[i].radius +
                           k_collision_model[j].radius +
                           COLLISION_MARGIN_M;
            if (collision_segment_distance_sq(segment_a[i], segment_b[i],
                                              segment_a[j], segment_b[j]) <=
                radius * radius)
            {
                return false;
            }
        }
    }
    return true;
}

static bool collision_joint_path_is_safe(const float start_q[JOINTNUM],
                                         const float target_q[JOINTNUM])
{
    for (uint8_t sample = 0U; sample <= COLLISION_PATH_SAMPLES; sample++)
    {
        float alpha = (float)sample / (float)COLLISION_PATH_SAMPLES;
        float q[JOINTNUM];
        for (uint8_t i = 0U; i < JOINTNUM; i++)
            q[i] = start_q[i] + alpha * (target_q[i] - start_q[i]);

        if (!collision_configuration_is_safe(q))
            return false;
    }
    return true;
}

static uint32_t configured_start_seq(void)
{
    return (s_active_arm == MASTER_GRAVITY_SAMPLE_ARM_LEFT)
               ? g_master_left_gravity_sample_start_seq
               : g_master_gravity_sample_start_seq;
}
static uint16_t configured_start_pair_id(void)
{
    return (s_active_arm == MASTER_GRAVITY_SAMPLE_ARM_LEFT)
               ? g_master_left_gravity_sample_start_pair_id
               : g_master_gravity_sample_start_pair_id;
}
static uint8_t configured_start_pass_reverse(void)
{
    return (s_active_arm == MASTER_GRAVITY_SAMPLE_ARM_LEFT)
               ? g_master_left_gravity_sample_start_pass_reverse
               : g_master_gravity_sample_start_pass_reverse;
}
static volatile master_axis_feedback_rad_t *active_feedback(void)
{
    return (s_active_arm == MASTER_GRAVITY_SAMPLE_ARM_LEFT)
               ? &g_master_left_axis_feedback_rad
               : &g_master_axis_feedback_rad;
}
static DmMotorInstance_s** active_dm_motors(void)
{
    return (s_active_arm == MASTER_GRAVITY_SAMPLE_ARM_LEFT)
                ? motor_devices_left_motor_dm_instance_s
                : motor_devices_motor_dm_instance_s;
}
static uint16_t configured_requested_points(void)
{
    return (s_active_arm == MASTER_GRAVITY_SAMPLE_ARM_LEFT)
               ? g_master_left_gravity_sample_requested_points
               : g_master_gravity_sample_requested_points;
}
static float active_yaw_downhill_deg(void)
{
    return (s_active_arm == MASTER_GRAVITY_SAMPLE_ARM_LEFT) ? YAW_DOWNHILL_RAD_LEFT : YAW_DOWNHILL_RAD_RIGHT;
}
static float master_gravity_sample_clampf(const float x, const float min, const float max){
    if (x < min) return min;
    if (x > max) return max;
    return x;
}
static float wrap_to_pi(float rad)
{
    while (rad < -PI) rad += 2*PI;
    while (rad > PI) rad -= 2*PI;
    return rad;
}
static uint32_t required_valid_mask(void){
    return MASTER_AXIS_VALID_P0 | MASTER_AXIS_VALID_P1 | MASTER_AXIS_VALID_P2 |
           MASTER_AXIS_VALID_P3 | MASTER_AXIS_VALID_P4 | MASTER_AXIS_VALID_P5;
}

static float get_axis_value(const sample_pose_rad_t* pose, const uint8_t axis_idx){
    switch (axis_idx)
    {
        case 0: return pose->p0;
        case 1: return pose->p1;
        case 2: return pose->p2;
        case 3: return pose->p3;
        case 4: return pose->p4;
        default: return pose->p5;
    }
}
static float p1_limit_from_p3(float p3_rad)
{
    if (p3_rad >= 7*PI/18) return -PI/4;
    if (p3_rad >= PI/4)
    {
        float t = (p3_rad - PI/4) / (7*PI/18 - PI/4);
        return 0.f + t * ( - PI/4);
    }
    return get_axis_max_red(1u);
}
static bool master_gravity_sample_if_pose_in_safe_range(const sample_pose_rad_t* pose){
    for (uint8_t i = 0; i < JOINTNUM - 1; i++)
    {
        float value = get_axis_value(pose, i);
        if (value < get_axis_min_red(i) || value > get_axis_max_red(i))
        {
            return false;
        }
    }
    return pose->p1 <= p1_limit_from_p3(pose->p3);
}
static bool pose_in_physical_entry_range(const sample_pose_rad_t* pose)
{
    for (uint8_t i = 0; i < JOINTNUM - 1; i++)
    {
        float value = get_axis_value(pose, i);
        if (value < (get_axis_physical_min_red(i) - CURRENT_ENTRY_TOLERANCE_RAD) ||
            value > (get_axis_physical_max_red(i) + CURRENT_ENTRY_TOLERANCE_RAD))
        {
            return false;
        }
    }
    return true;
}
static master_gravity_sample_arm_e custom_requested_arm(void)
{
    // if (vt03_rx_message.mode_sw == 0U)
    //     return MASTER_GRAVITY_SAMPLE_ARM_NONE;
    if (vt03_rx_message.mode_sw == 1U)
        return MASTER_GRAVITY_SAMPLE_ARM_NONE;
    if (vt03_rx_message.mode_sw == 2U)
        return MASTER_GRAVITY_SAMPLE_ARM_RIGHT;
    return MASTER_GRAVITY_SAMPLE_ARM_NONE;
}
// static master_gravity_sample_arm_e remote_request_arm_state_select(void)
// {
//     if (vt03_rx_message.mode_sw == 1U)
//         return MASTER_GRAVITY_SAMPLE_ARM_NONE;
//     if (vt03_rx_message.mode_sw == 2U)
//         return MASTER_GRAVITY_SAMPLE_ARM_RIGHT;
//     return MASTER_GRAVITY_SAMPLE_ARM_NONE;
// }
static bool master_gravity_sample_safe_requested(void)
{
    return vt03_rx_message.mode_sw == 1U;
}
static bool master_gravity_sample_skip_edge_triggered(void)
{
    bool triggered = false;
    if (vt03_rx_message.ch_0 <= VT03_SKIP_CH0_TRIGGER){
        if (vt03_ch0_skip_latched == 0U){
            vt03_ch0_skip_latched = 1U;
            triggered = true;
            vt03_rx_message.ch_0 = 500;
        }
    }else if (vt03_rx_message.ch_0 > VT03_SKIP_CH0_RALEASE)
    {
        vt03_ch0_skip_latched = 0U;
    }return triggered;
}
static float axis_hash_fraction(
    const uint16_t idx,
    const uint16_t count,
    const uint16_t stride,
    const uint16_t offset)
{
    if (count == 0)
        return 0.5f;
    uint16_t bin = (uint16_t)(((uint32_t)idx * stride + offset) % count);
    return ((float)bin + 0.5f) / (float)count;
}
static float lerp(float a, float b, float u)
{
    return a + u * (b - a);
}
/*
* 前40个
    0附近
    小范围
    validation
       ↓
    检查算法基本正确


后840个
    整个工作范围
    broad coverage
       ↓
    尽可能覆盖各种关节组合
 */
static void make_validation_pose_through_hash_fraction(uint16_t pair_idx, sample_pose_rad_t* pose)
{
    const float span_scale = 0.25f;
    float u0 = axis_hash_fraction(pair_idx, SAMPLE_VERIFY_POINT, 13U, 2U) - 0.5f;
    float u1 = axis_hash_fraction(pair_idx, SAMPLE_VERIFY_POINT, 19U, 5U) - 0.5f;
    float u2 = axis_hash_fraction(pair_idx, SAMPLE_VERIFY_POINT, 23U, 7U) - 0.5f;
    float u3 = axis_hash_fraction(pair_idx, SAMPLE_VERIFY_POINT, 29U, 11U) - 0.5f;
    float u4 = axis_hash_fraction(pair_idx, SAMPLE_VERIFY_POINT, 31U, 13U) - 0.5f;
    float u5 = axis_hash_fraction(pair_idx, SAMPLE_VERIFY_POINT, 37U, 17U) - 0.5f;

    pose->p0 = u0 * (get_axis_max_red(0U) - get_axis_min_red(0U)) * span_scale;
    pose->p1 = u1 * (get_axis_max_red(1U) - get_axis_min_red(1U)) * span_scale;
    pose->p2 = u2 * (get_axis_max_red(2U) - get_axis_min_red(2U)) * span_scale;
    pose->p3 = u3 * (get_axis_max_red(3U) - get_axis_min_red(3U)) * span_scale;
    pose->p4 = u4 * (get_axis_max_red(4U) - get_axis_min_red(4U)) * span_scale;
    pose->p5 = u5 * (get_axis_max_red(5U) - get_axis_min_red(5U)) * span_scale;
}
static void make_broad_pose_through_hash_fraction(uint16_t pair_idx, sample_pose_rad_t* pose)
{
    uint16_t idx = (pair_idx >= SAMPLE_VERIFY_POINT) ? (uint16_t)(pair_idx - SAMPLE_VERIFY_POINT) : pair_idx;
    uint16_t count = SAMPLE_MAX_POINTS - SAMPLE_VERIFY_POINT;

    float u0 = axis_hash_fraction(idx, count, 137U,  17U);
    float u1 = axis_hash_fraction(idx, count, 251U,  31U);
    float u2 = axis_hash_fraction(idx, count, 367U,  43U);
    float u3 = axis_hash_fraction(idx, count, 509U,  59U);
    float u4 = axis_hash_fraction(idx, count, 631U,  71U);
    float u5 = axis_hash_fraction(idx, count, 743U,  97U);

    pose->p0 = lerp(get_axis_min_red(0U), get_axis_max_red(0U), u0);
    pose->p3 = lerp(get_axis_min_red(3U), get_axis_max_red(3U), u3);
    float temp_p1_max = p1_limit_from_p3(pose->p3);
    pose->p1 = lerp(get_axis_min_red(1U), temp_p1_max, u1);
    pose->p2 = lerp(get_axis_min_red(2U), get_axis_max_red(2U), u2);
    pose->p4 = lerp(get_axis_min_red(4U), get_axis_max_red(4U), u4);
    pose->p5 = lerp(get_axis_min_red(5U), get_axis_max_red(5U), u5);

    if ((idx % 35U) == 2U) pose->p1 = get_axis_min_red(1U);
    if ((idx % 35U) == 3U) pose->p1 = get_axis_max_red(1U);
    if ((idx % 40U) == 4U) pose->p3 = get_axis_min_red(3U);
    if ((idx % 40U) == 5U) pose->p3 = get_axis_max_red(3U);
    if ((idx % 45U) == 6U) pose->p5 = get_axis_min_red(5U);
    if ((idx % 45U) == 7U) pose->p5 = get_axis_max_red(5U);

    temp_p1_max = p1_limit_from_p3(pose->p3);
    if (pose->p1 > temp_p1_max) pose->p1 = temp_p1_max;
}
static bool master_gravity_sample_make_target_pose(uint16_t pair_idx, sample_pose_rad_t* pose)
{
    if (pair_idx >= SAMPLE_MAX_POINTS || pose == NULL) return false;
    if (pair_idx < SAMPLE_VERIFY_POINT) make_validation_pose_through_hash_fraction(pair_idx, pose);
    else make_broad_pose_through_hash_fraction(pair_idx, pose);

    pose->p0 = master_gravity_sample_clampf(pose->p0, get_axis_min_red(0U), get_axis_max_red(0U));
    pose->p2 = master_gravity_sample_clampf(pose->p2, get_axis_min_red(2U), get_axis_max_red(2U));
    pose->p3 = master_gravity_sample_clampf(pose->p3, get_axis_min_red(3U), get_axis_max_red(3U));
    pose->p1 = master_gravity_sample_clampf(pose->p1, get_axis_min_red(1U), p1_limit_from_p3(pose->p3));
    pose->p4 = master_gravity_sample_clampf(pose->p4, get_axis_min_red(4U), get_axis_max_red(4U));
    pose->p5 = master_gravity_sample_clampf(pose->p5, get_axis_min_red(5U), get_axis_max_red(5U));
    return master_gravity_sample_if_pose_in_safe_range(pose);
}
//数据打包
static char* pack_append_char(char* p, char* end, char c)
{
    if (p < end) *p++ = c;
    return p;
}
static char* pack_append_str(char* p, char* end, const char* s)
{
    while (s != NULL && *s != '\0' && p < end) *p++ = *s++;
    return p;
}
static char* pack_append_uint32(char* p, char* end, uint32_t v)
{
    char tmp[10];
    uint8_t n = 0U;
    do {
        tmp[n++] = (char)('0' + (v % 10U));
        v /= 10U;
    } while (v != 0U && n < sizeof(tmp));
    while (n > 0U) {
        p = pack_append_char(p, end, tmp[--n]);
    }
    return p;
}
static char* pack_append_int32(char* p, char* end, int32_t u)
{
    if (u < 0) {
        p = pack_append_char(p, end, '-');
        u = -u;
    }return pack_append_uint32(p, end, (uint32_t)u);
}
static char* pack_append_fixed_float(char* p, char* end, float value, uint8_t decimals)
{
    uint32_t scale = 1U;
    for (uint8_t i = 0U; i < decimals; i++) {
        scale *= 10U;
    }

    if (value < 0.0f) {
        p = pack_append_char(p, end, '-');
        value = -value;
    }

    uint32_t scaled = (uint32_t)(value * (float)scale + 0.5f);
    uint32_t whole = scaled / scale;
    uint32_t frac = scaled % scale;
    p = pack_append_uint32(p, end, whole);
    if (decimals > 0U) {
        p = pack_append_char(p, end, '.');
        uint32_t div = scale / 10U;
        while (div > 0U) {
            p = pack_append_char(p, end, (char)('0' + (frac / div) % 10U));
            div /= 10U;
        }
    }
    return p;
}
static char pack_hex_digit(uint8_t value)
{
    value &= 0x0FU;
    return (char)((value < 10U) ? ('0' + value) : ('A' + value - 10U));
}
static void pack_uart_emit_checksum_line(char* line, char* p)
{
    char* end = line + 640;
    uint8_t xor8 = 0U;
    for (char* it = line; it < p; it++)
        xor8 ^= (uint8_t)(*it);

    p = pack_append_char(p, end, '*');
    p = pack_append_char(p, end, pack_hex_digit((uint8_t)(xor8 >> 4)));
    p = pack_append_char(p, end, pack_hex_digit(xor8));
    p = pack_append_char(p, end, '\r');
    p = pack_append_char(p, end, '\n');

    uint16_t len = (uint16_t)(p - line);
    HAL_StatusTypeDef status;
    if ((huart1.Init.WordLength == UART_WORDLENGTH_9B) && (huart1.Init.Parity == UART_PARITY_NONE))
    {
        uint16_t tx_msg[640];
        for (uint16_t i = 0U; i < len; i++)
            tx_msg[i] = (uint16_t)((uint8_t)line[i]);
        status = HAL_UART_Transmit(&huart1, (uint8_t* )tx_msg, len, 50U);
    }else
        status = HAL_UART_Transmit(&huart1, (uint8_t* )line, len, 50U);

    if (status == HAL_OK)
        g_master_gravity_sample_debug.uart_tx_count ++;
    else
        g_master_gravity_sample_debug.uart_tx_fail_count ++;
}
static void pack_emit_meta(void)
{
    char line[640];
    char* p = line;
    char* end = line + sizeof(line) - 8U;
    p = pack_append_str(p, end, (s_active_arm == MASTER_GRAVITY_SAMPLE_ARM_LEFT)
                               ? "GRAVMC_LEFT_META,v1,axis,p0,p1,p2,p3,p4,p5,unit,rad,tau_unit,mixed,yaw_downhill_deg,"
                               : "GRAVMC_META,v1,axis,p0,p1,p2,p3,p4,p5,unit,rad,tau_unit,mixed,yaw_downhill_deg,");
    p = pack_append_fixed_float(p, end, active_yaw_downhill_deg(), 6U);
    p = pack_append_str(p, end, ",slope_deg,");//坡度
    p = pack_append_fixed_float(p, end, YAW_SLOPE_RAD, 3U);
    p = pack_append_str(p, end, (s_active_arm == MASTER_GRAVITY_SAMPLE_ARM_LEFT)
                               ? ",start_rc,rc_ctrl.s0_eq_1,safe_rc,rc_ctrl.s1_eq_1,skip_rc,rc_ctrl.ch4_le_-600"
                               : ",start_rc,rc_ctrl.s0_eq_2,safe_rc,rc_ctrl.s1_eq_1,skip_rc,rc_ctrl.ch4_le_-600");
    p = pack_append_str(p, end, "resume_pair,");
    p = pack_append_uint32(p, end, configured_start_pair_id());
    p = pack_append_str(p, end, "resume_pass");
    p = pack_append_char(p, end, (configured_start_pass_reverse() != 0U) ? 'R' : 'F');
    p = pack_append_str(p, end, ",resume_seq,");
    p = pack_append_uint32(p, end, configured_start_seq());
    pack_uart_emit_checksum_line(line, p);
}
static void pack_emit_debug(const char *state, const char *reason)
{
    char line[640];
    char* p = line;
    char* end = line + sizeof(line) - 8U;
    p = pack_append_str(p, end, (s_active_arm == MASTER_GRAVITY_SAMPLE_ARM_LEFT)
                           ? "GRAVMC_LEFT_DBG,v1,"
                           : "GRAVMC_DBG,v1,");
    p = pack_append_uint32(p, end, HAL_GetTick());
    p = pack_append_char(p, end, ',');
    p = pack_append_str(p, end, state);
    p = pack_append_char(p, end, ',');
    p = pack_append_uint32(p, end, s_pair_id);
    p = pack_append_char(p, end, ',');
    p = pack_append_str(p, end, reason);
    p = pack_append_char(p, end, ',');
    p = pack_append_fixed_float(p, end, g_master_gravity_sample_debug.err_max_deg, 3U);
    p = pack_append_char(p, end, ',');
    p = pack_append_fixed_float(p, end, g_master_gravity_sample_debug.qdot_max_rad_s, 5U);
    p = pack_append_char(p, end, ',');
    p = pack_append_uint32(p, end, active_feedback()->valid_mask);
    pack_uart_emit_checksum_line(line, p);
}
static void update_debug_feedback(void)
{
    volatile master_axis_feedback_rad_t* feedback = active_feedback();
    g_master_gravity_sample_debug.feedback_rad[0] = feedback->p0_rad;
    g_master_gravity_sample_debug.feedback_rad[1] = feedback->p1_rad;
    g_master_gravity_sample_debug.feedback_rad[2] = feedback->p2_rad;
    g_master_gravity_sample_debug.feedback_rad[3] = feedback->p3_rad;
    g_master_gravity_sample_debug.feedback_rad[4] = feedback->p4_rad;
    g_master_gravity_sample_debug.feedback_rad[5] = feedback->p5_rad;
    //todo:看看这边要不要全环绕处理，原先最末端的一个编码器是给了全环绕处理的，相信达妙，上面的都看看
    // g_master_gravity_sample_debug.feedback_rad[6] = feedback->p6_rad;
    g_master_gravity_sample_debug.active_arm = (uint8_t)s_active_arm;
    g_master_gravity_sample_debug.vt03_swmode = vt03_rx_message.mode_sw;
    g_master_gravity_sample_debug.vt03_ch[0] = vt03_rx_message.ch_0;
    g_master_gravity_sample_debug.vt03_ch[1] = vt03_rx_message.ch_1;
    g_master_gravity_sample_debug.vt03_ch[2] = vt03_rx_message.ch_2;
    g_master_gravity_sample_debug.vt03_ch[3] = vt03_rx_message.ch_3;
}
static void read_feedback_rad(float out[JOINTNUM])
{
    volatile master_axis_feedback_rad_t* feedback = active_feedback();
    out[0] = feedback->p0_rad;
    out[1] = feedback->p1_rad;
    out[2] = feedback->p2_rad;
    out[3] = feedback->p3_rad;
    out[4] = feedback->p4_rad;
    out[5] = feedback->p5_rad;
    out[6] = feedback->p6_rad;
}

static float max_qdot_update(const float feedback_rad[JOINTNUM - 1])
{
    float max_qdot = 0.0f;
    for (uint8_t i = 0U; i < JOINTNUM - 1; i++) {
        float qdot = fabsf((feedback_rad[i] - s_last_feedback_rad[i]) / SAMPLE_DT_S);
        if (qdot > max_qdot) {
            max_qdot = qdot;
        }
    }
    for (uint8_t i = 0U; i < JOINTNUM; i++) {
        //todo：这边 s_last_feedback_rad 是最后一个数据位直接随便了？没给值啊
        s_last_feedback_rad[i] = feedback_rad[i];
    }
    return max_qdot;
}
static float max_tracking_error_deg(const float feedback_rad[JOINTNUM], const float target_rad[JOINTNUM])
{
    float err_max = 0.0f;
    for (uint8_t i = 0U; i < JOINTNUM - 1; i++) {
        float err = fabsf((target_rad[i] - feedback_rad[i]) * RAD_TO_DEG);
        if (err > err_max) {
            err_max = err;
        }
    }
    return err_max;
}
static float compute_segment_time_s(const float current_rad[JOINTNUM], const float target_rad[JOINTNUM])
{
    const float speed_scale = SEGMENT_SPEED_SCALE;
    float segment_time = SEGMENT_MIN_TIME_S / speed_scale;
    for (uint8_t i = 0U; i < JOINTNUM - 1; i++) {
        float delta_deg = fabsf((target_rad[i] - current_rad[i]) * RAD_TO_DEG);
        float axis_time = delta_deg / (k_axis_speed_deg_s[i] * speed_scale) +
                          SEGMENT_PADDING_TIME_S / speed_scale;
        if (axis_time > segment_time) {
            segment_time = axis_time;
        }
    }
    float max_segment_time = SEGMENT_MAX_TIME_S / speed_scale;
    if (segment_time > max_segment_time) {
        segment_time = max_segment_time;
    }
    return segment_time;
}
static void set_target_from_pose(const sample_pose_rad_t* pose)
{
    s_target_rad[0] = pose->p0;
    s_target_rad[1] = pose->p1;
    s_target_rad[2] = pose->p2;
    s_target_rad[3] = pose->p3;
    s_target_rad[4] = pose->p4;
    s_target_rad[5] = pose->p5;
    s_target_rad[6] = s_end_effector_hold_rad;

    g_master_gravity_sample_debug.target_rad[0] = pose->p0;
    g_master_gravity_sample_debug.target_rad[1] = pose->p1;
    g_master_gravity_sample_debug.target_rad[2] = pose->p2;
    g_master_gravity_sample_debug.target_rad[3] = pose->p3;
    g_master_gravity_sample_debug.target_rad[4] = pose->p4;
    g_master_gravity_sample_debug.target_rad[5] = pose->p5;

}
static bool current_pose_safe(void)
{
    volatile master_axis_feedback_rad_t* feedback = active_feedback();
    sample_pose_rad_t pose = {
        .p0 = feedback->p0_rad,
        .p1 = feedback->p1_rad,
        .p2 = feedback->p2_rad,
        .p3 = feedback->p3_rad,
        .p4 = feedback->p4_rad,
        .p5 = feedback->p5_rad,
    };return pose_in_physical_entry_range(&pose);
}
static bool start_move_to_pair(uint16_t pair_id)
{
    vt03_rx_message.ch_0 = 500;

    sample_pose_rad_t pose;
    float current_rad[JOINTNUM];
    s_last_path_collision = 0U;
    if (!master_gravity_sample_make_target_pose(pair_id, &pose))
    {
        g_master_gravity_sample_debug.skipped_point_count ++;
        return false;
    }
    set_target_from_pose(&pose);
    read_feedback_rad(current_rad);

    if (!collision_joint_path_is_safe(current_rad, s_target_rad))
    {
        s_last_path_collision = 1U;
        return false;
    }

    float segment_time_s = compute_segment_time_s(current_rad, s_target_rad);

    trajectory_init(&s_traj);
    trajectory_set_mode(&s_traj, TRAJECTORY_ATTITUDE_TRANSITION);
    trajectory_set_continuous_waypoints(&s_traj, true);
    if (! trajectory_add_waypoint(&s_traj, s_target_rad, segment_time_s))
        return false;
    trajectory_start(&s_traj, current_rad);
    for (uint8_t i = 0U; i < JOINTNUM; i++)
    {
        s_command_rad[i] = current_rad[i];
        s_last_feedback_rad[i] = current_rad[i];
    }
    s_wait_ticks = 0U;
    s_stable_ticks = 0U;
    return true;
}
void apply_motor_control(const float command_rad[JOINTNUM])
{
    g_master_gravity_sample_debug.control_apply_count ++;
    for (uint8_t i = 0U; i < MASTER_DM_COUNT; i++){
        Motor_Dm_Mit_Control(motor_devices_motor_dm_instance_s[i],
                            command_rad[i], 0, gravity_alg_identification.tau_cmd[i]);
        #ifdef CAN_TRANSMIT_MASTER_GRAVITY_SAMPLING
        if (Motor_Dm_Transmit(motor_devices_motor_dm_instance_s[i]))
            g_master_gravity_sample_debug.yaw_control_tx_count++;
        else g_master_gravity_sample_debug.yaw_control_tx_fail_count++;
        #endif
        g_master_gravity_sample_debug.dm_control_service_count[i] ++;
    }
}
static void enter_fault(sample_fault_e fault, const char* reason)
{
    s_state = MASTER_GRAVITY_STATE_FAULT;
    g_master_gravity_sample_debug.state = (uint8_t) s_state;
    g_master_gravity_sample_debug.last_fault = (uint8_t) fault;
    pack_emit_debug("FAULT", reason);
}
static void sample_accum_reset(void)
{
    for (uint8_t i = 0U; i < SAMPLE_Q_FIELD_COUNT; i++)
        s_sample_q_sum[i] = 0.f;
    for (uint8_t i = 0U; i < JOINTNUM; i++)
    {
        s_sample_tau_sum[i] = 0.0f;
        s_sample_cmd_sum[i] = 0.f;
    }s_sample_count = 0;
}
static void sample_accum_add(void)
{
    volatile master_axis_feedback_rad_t* feedback = active_feedback();
    DmMotorInstance_s** dm_motors = active_dm_motors();

    s_sample_q_sum[0] += feedback->p0_rad;
    s_sample_q_sum[1] += feedback->p1_rad;
    s_sample_q_sum[2] += feedback->p2_rad;
    s_sample_q_sum[3] += feedback->p3_rad;
    s_sample_q_sum[4] += feedback->p4_rad;
    s_sample_q_sum[5] += feedback->p5_rad;
    s_sample_q_sum[6] += feedback->p6_rad;

    s_sample_tau_sum[0] += dm_motors[MASTER_DM_P0]->message.torque;
    s_sample_tau_sum[1] += dm_motors[MASTER_DM_P1]->message.torque;
    s_sample_tau_sum[2] += dm_motors[MASTER_DM_P2]->message.torque;
    s_sample_tau_sum[3] += dm_motors[MASTER_DM_P3]->message.torque;
    s_sample_tau_sum[4] += dm_motors[MASTER_DM_P4]->message.torque;
    s_sample_tau_sum[5] += dm_motors[MASTER_DM_P5]->message.torque;

    for (uint8_t i = 0U; i < JOINTNUM; i++)
        s_sample_cmd_sum[i] += gravity_alg_identification.tau_cmd[i];

    s_sample_count ++;
}

// GRAVMC_LEFT,v1,36,36,F,58231,59.4780,-7.8330,-28.2094,78.0000,-21.0834,60.1625,-29.1318,-6.4491,-26.9938,77.9274,77.9274,-20.6877,-979.5,-2.8831,-0.9549,0.0352,-0.0526,-1094.6,0.0000,0.0000,0.0000,0.0000,1.3839,0.00000,29,36.0,33.0,30.0,31.0,31*5C
static void emit_sample(void)
{
    char line[640];
    char* p = line;
    char* end = line + sizeof(line) - 8U;
    float inv_n = 1.f / (float) s_sample_count;

    DmMotorInstance_s** dm_motors = active_dm_motors();
    volatile master_axis_feedback_rad_t* feedback = active_feedback();
    p = pack_append_str(p, end, (s_active_arm == MASTER_GRAVITY_SAMPLE_ARM_LEFT)
                                    ? "GRAVMC_LEFT,v1,"
                                    : "GRAVMC,v1,");
    //todo：这个s_seq是干嘛的
    p = pack_append_uint32(p, end, s_seq++);
    p = pack_append_char(p, end, ',');
    p = pack_append_uint32(p, end, s_pair_id);
    p = pack_append_char(p, end, ',');
    p = pack_append_char(p, end, s_pass_reverse ? 'R' : 'F');
    p = pack_append_char(p, end, ',');
    p = pack_append_uint32(p, end, HAL_GetTick());

    for (uint8_t i = 0U; i < JOINTNUM - 1; i++)
    {
        p = pack_append_char(p, end, ',');
        p=pack_append_fixed_float(p, end, g_master_gravity_sample_debug.target_rad[i], 4U);
    }
    for (uint8_t i = 0U; i < SAMPLE_Q_FIELD_COUNT; i++)
    {
        p = pack_append_char(p, end, ',');
        p = pack_append_fixed_float(p, end, s_sample_q_sum[i] * inv_n, 4U);
    }
    //todo:注意这里源码是分电机种类进行小数位数保留，我这边全都去掉了
    for (uint8_t i = 0U; i < JOINTNUM - 1; i++)
    {
        p = pack_append_char(p, end, ',');
        p = pack_append_fixed_float(p, end, s_sample_tau_sum[i] * inv_n, 4U);
    }
    for (uint8_t i = 0U; i < JOINTNUM - 1; i++)
    {
        p = pack_append_char(p, end, ',');
        p = pack_append_fixed_float(p, end, s_sample_cmd_sum[i] * inv_n, 4U);
    }

    p = pack_append_char(p, end, ',');
    p = pack_append_fixed_float(p, end, g_master_gravity_sample_debug.err_max_deg, 4U);
    p = pack_append_char(p, end, ',');
    p = pack_append_fixed_float(p, end, g_master_gravity_sample_debug.qdot_max_rad_s, 5U);
    p = pack_append_char(p, end, ',');
    //mos管侧温度
    p = pack_append_fixed_float(p, end, dm_motors[MASTER_DM_P0]->message.tem_mos, 1U);
    p = pack_append_char(p, end, ',');
    p = pack_append_fixed_float(p, end, dm_motors[MASTER_DM_P1]->message.tem_mos, 1U);
    p = pack_append_char(p, end, ',');
    p = pack_append_fixed_float(p, end, dm_motors[MASTER_DM_P2]->message.tem_mos, 1U);
    p = pack_append_char(p, end, ',');
    p = pack_append_fixed_float(p, end, dm_motors[MASTER_DM_P3]->message.tem_mos, 1U);
    p = pack_append_char(p, end, ',');
    p = pack_append_fixed_float(p, end, dm_motors[MASTER_DM_P4]->message.tem_mos, 1U);
    p = pack_append_char(p, end, ',');
    p = pack_append_fixed_float(p, end, dm_motors[MASTER_DM_P5]->message.tem_mos, 1U);
    p = pack_append_char(p, end, ',');
    //记录7个位置是否全有效
    p = pack_append_uint32(p, end, feedback->valid_mask);
    pack_uart_emit_checksum_line(line, p);
}
static void advance_pair_or_finish(void)
{
    if (!s_pass_reverse)
    {
        s_pair_id++;
        if (s_pair_id >= s_requested_points)
        {
            s_pass_reverse = true;
            s_pair_id = (uint16_t)(s_requested_points - 1U);
        }
    }else
    {
        if (s_pair_id == 0U)
        {
            s_state = MASTER_GRAVITY_STATE_DONE;
            g_master_gravity_sample_debug.state = (uint8_t)s_state;
            pack_emit_debug("DONE", "OK");
            return;
        }s_pair_id--;
    }s_state = MASTER_GRAVITY_STATE_NEXT;
}
//真正的控制！开始了！
void master_gravity_sampling_init(void)
{
    //todo:看一下源码的电机初始化放在哪里了？应该是在总控里面
    // motor_devices_init();
    //一切的一切初始化
    trajectory_init(&s_traj);
    s_can_recovery_paused = 0U;
    g_master_gravity_sample_requested_points = SAMPLE_DEFAULT_POINTS;
    g_master_gravity_sample_debug.requested_points = SAMPLE_DEFAULT_POINTS;
    g_master_gravity_sample_debug.start_pair_id = 0U;
    g_master_gravity_sample_debug.start_pass_reverse = 0U;
    g_master_gravity_sample_debug.start_seq = 0U;
    g_master_gravity_sample_debug.active_arm = (uint8_t)MASTER_GRAVITY_SAMPLE_ARM_NONE;
}

master_gravity_sample_arm_e master_gravity_sample_arm_get(void)
{
    return s_active_arm;
}

bool master_gravity_sampling_service_2ms(void)
{
    if (vt03_rx_message.mode_sw == 2U)
        gravity_alg_2ms_service();

    master_gravity_sample_arm_e requested_arm = custom_requested_arm();
    g_master_gravity_sample_debug.loop_count++;
    update_debug_feedback();
    bool skip_edge = master_gravity_sample_skip_edge_triggered();

    if (master_gravity_sample_safe_requested())
    {
        g_master_gravity_sample_debug.rc_safe_mode_count++;
        s_state = MASTER_GRAVITY_STATE_IDLE;
        s_active_arm = MASTER_GRAVITY_SAMPLE_ARM_NONE;
        s_can_recovery_paused = 0U;
        sample_accum_reset();
        g_master_gravity_sample_debug.state = (uint8_t)s_state;
        g_master_gravity_sample_debug.active = 0U;
        g_master_gravity_sample_debug.active_arm = (uint8_t)s_active_arm;
    }

    if (s_state != MASTER_GRAVITY_STATE_IDLE && requested_arm != s_active_arm)
    {
        s_state = MASTER_GRAVITY_STATE_IDLE;
        s_active_arm = MASTER_GRAVITY_SAMPLE_ARM_NONE;
        s_can_recovery_paused = 0U;
        sample_accum_reset();
        g_master_gravity_sample_debug.state = (uint8_t)s_state;
        g_master_gravity_sample_debug.active = 0U;
        g_master_gravity_sample_debug.active_arm = (uint8_t)s_active_arm;
    }

    if (s_state == MASTER_GRAVITY_STATE_IDLE)
    {
        if (requested_arm == MASTER_GRAVITY_SAMPLE_ARM_NONE)
        {
            g_master_gravity_sample_debug.state = (uint8_t)s_state;
            g_master_gravity_sample_debug.active = 0U;
            return false;
        }

    s_active_arm = requested_arm;
    update_debug_feedback();
    s_requested_points = configured_requested_points();
    if (s_requested_points == 0U)
        s_requested_points = SAMPLE_DEFAULT_POINTS;
    if (s_requested_points > SAMPLE_MAX_POINTS)
        s_requested_points = SAMPLE_MAX_POINTS;
    uint16_t start_pair_id = configured_start_pair_id();
    if (start_pair_id >= s_requested_points)
        start_pair_id = (uint16_t)(s_requested_points - 1U);
    uint8_t start_pass_reverse = (configured_start_pass_reverse() != 0U) ? 1U : 0U;

    g_master_gravity_sample_debug.requested_points = s_requested_points;
    g_master_gravity_sample_debug.start_pair_id = start_pair_id;
    g_master_gravity_sample_debug.start_pass_reverse = start_pass_reverse;
    g_master_gravity_sample_debug.start_seq = configured_start_seq();
    s_pair_id = start_pair_id;
    s_pass_reverse = start_pass_reverse;
    s_seq = configured_start_seq();
    s_end_effector_hold_rad = active_feedback()->p6_rad;
    pack_emit_meta();
    s_state = MASTER_GRAVITY_STATE_ARM;
    }

    g_master_gravity_sample_debug.state = (uint8_t)s_state;
    g_master_gravity_sample_debug.pair_id = s_pair_id;
    g_master_gravity_sample_debug.pass = s_pass_reverse;
    g_master_gravity_sample_debug.seq = s_seq;
    g_master_gravity_sample_debug.active = 1U;

    if (s_state == MASTER_GRAVITY_STATE_FAULT) {
        s_state = MASTER_GRAVITY_STATE_IDLE;
        s_active_arm = MASTER_GRAVITY_SAMPLE_ARM_NONE;
        s_can_recovery_paused = 0U;
        g_master_gravity_sample_debug.state = (uint8_t)s_state;
        g_master_gravity_sample_debug.active = 0U;
        g_master_gravity_sample_debug.active_arm = (uint8_t)s_active_arm;
        return false;
    }

    if ((active_feedback()->valid_mask & required_valid_mask()) != required_valid_mask()) {
        enter_fault(SAMPLE_FAULT_FEEDBACK, "FEEDBACK");
        return false;
    }

    if (s_can_recovery_paused != 0U) {
        s_can_recovery_paused = 0U;
        if (!start_move_to_pair(s_pair_id)) {
            enter_fault(SAMPLE_FAULT_TRAJECTORY, "CAN_RESTART");
            return false;
        }
        s_state = MASTER_GRAVITY_STATE_MOVE;
        pack_emit_debug("CAN_RECOVER", "RESTART");
        return true;
    }

    if (s_state != MASTER_GRAVITY_STATE_DONE &&
        s_state != MASTER_GRAVITY_STATE_FAULT &&
        skip_edge) {
        g_master_gravity_sample_debug.rc_ch4_skip_trigger_count++;
        g_master_gravity_sample_debug.skipped_point_count++;
        sample_accum_reset();
        pack_emit_debug("SKIP", "custom_CH0");
        advance_pair_or_finish();
        return true;
    }

    if (s_state == MASTER_GRAVITY_STATE_DONE) {
        if (g_master_gravity_sample_hold_after_done != 0U) {
            apply_motor_control(s_target_rad);
            return true;
        }
        return false;
    }

    switch (s_state)
    {
    case MASTER_GRAVITY_STATE_ARM:
        if (! current_pose_safe())
        {
            enter_fault(SAMPLE_FAULT_CURRENT_RANGE, "CURRENT RANGE");
            return false;
        }
        if (! start_move_to_pair(s_pair_id))
        {
            enter_fault(s_last_path_collision ? SAMPLE_FAULT_COLLISION : SAMPLE_FAULT_TARGET_RANGE,
                        s_last_path_collision ? "COLLISION" : "TARGET_RANGE");
            return false;
        }
        pack_emit_debug("START", "OK");
        apply_motor_control(s_command_rad);
        s_state = MASTER_GRAVITY_STATE_MOVE;
        break;

    case MASTER_GRAVITY_STATE_MOVE:{
            float feedback_rad[JOINTNUM];
            read_feedback_rad(feedback_rad);
            if (!trajectory_update(&s_traj, SAMPLE_DT_S, feedback_rad, s_command_rad)) {
                enter_fault(SAMPLE_FAULT_TRAJECTORY, "TRAJECTORY");
                return false;
            }

            if (!collision_configuration_is_safe(s_command_rad))
            {
                enter_fault(SAMPLE_FAULT_COLLISION, "COLLISION");
                apply_motor_control(feedback_rad);
                return false;
            }

            apply_motor_control(s_command_rad);
            if (! s_traj.is_running)
            {
                s_state = MASTER_GRAVITY_STATE_WAIT_STABLE;
                s_wait_ticks = 0U;
                s_stable_ticks = 0U;
            }break;
    }

    case MASTER_GRAVITY_STATE_WAIT_STABLE:{
            float feedback_rad[JOINTNUM];
            read_feedback_rad(feedback_rad);
            float qdot_max = max_qdot_update(feedback_rad);
            float err_max = max_tracking_error_deg(feedback_rad, s_target_rad);
            g_master_gravity_sample_debug.qdot_max_rad_s = qdot_max;
            g_master_gravity_sample_debug.err_max_deg = err_max;

            apply_motor_control(s_target_rad);
            if (err_max <= STABLE_ERR_MAX_DEG && qdot_max <= STABLE_QDOT_MAX_RAD_S)
                s_stable_ticks++;
            else
                s_stable_ticks = 0U;
            g_master_gravity_sample_debug.stable_ticks = s_stable_ticks;
            s_wait_ticks++;

            if (s_stable_ticks >= STABLE_REQUIRED_TICKS)
            {
                sample_accum_reset();
                s_state = MASTER_GRAVITY_STATE_SAMPLE;
            }else if (s_wait_ticks >= WAIT_STABLE_TIMEOUT_TICKS)
            {
                g_master_gravity_sample_debug.wait_bad_count++;
                pack_emit_debug("WAIT_BAD", "SKIP");
                advance_pair_or_finish();
            }
            break;
    }

    case MASTER_GRAVITY_STATE_SAMPLE:
        apply_motor_control(s_target_rad);
        sample_accum_add();
        if (s_sample_count >= SAMPLE_AVG_FRAMES)
        {
            emit_sample();
            advance_pair_or_finish();
        }break;

    case MASTER_GRAVITY_STATE_NEXT:
        if (! start_move_to_pair(s_pair_id))
        {
            g_master_gravity_sample_debug.skipped_point_count++;
            if (s_last_path_collision)
                pack_emit_debug("SKIP", "COLLISION");
            advance_pair_or_finish();
        }else
            s_state = MASTER_GRAVITY_STATE_MOVE;
        break;

    default:break;
    }

    g_master_gravity_sample_debug.state = (uint8_t)s_state;
    g_master_gravity_sample_debug.pair_id = s_pair_id;
    g_master_gravity_sample_debug.pass = s_pass_reverse;
    return true;
}

