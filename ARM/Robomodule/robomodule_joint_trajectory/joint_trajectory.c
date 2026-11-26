//
// Created by didib on 2026/9/30.
//
//采用s型曲线进行轨迹规划
#include "joint_trajectory.h"
#include <string.h>
//堵转检测和输出速度限幅
#define TRAJECTORY_STALL_ERROR_THRESHOLD_RAD   (12.0f * 3.14159265358979323846f / 180.0f)
#define TRAJECTORY_STALL_MOTION_THRESHOLD_RAD  (1.5f * 3.14159265358979323846f / 180.0f)
#define TRAJECTORY_STALL_COMMAND_THRESHOLD_RAD (6.0f * 3.14159265358979323846f / 180.0f)
#define TRAJECTORY_STALL_HOLD_TIME_S           0.8f
#define MAX_ANGLE_VELOCITY_RAD_S               (360.0f * 3.14159265358979323846f / 180.0f)

volatile bool g_joint_trajectory_safety_hold = false;

static void trajectory_copy_rads(float dst[JOINTNUM], const float src[JOINTNUM])
{
    for (uint8_t i = 0; i < JOINTNUM; i++)
        dst[i] = src[i];
}
//进入保持状态
static void trajectory_enter_stall_hold(joint_trajectory_t* traj, const float feeback_rads[JOINTNUM], uint8_t axis)
{
    traj->is_stall_hold = true;
    traj->stall_axis = axis;
    g_joint_trajectory_safety_hold = true;
    //将保持位姿设置为当前位置，同时设置全局标志位
    trajectory_copy_rads(traj->stall_hold_rads, feeback_rads);
    trajectory_copy_rads(traj->last_out_rads, feeback_rads);
}
//检查保持条件
static bool trajectory_check_stall(joint_trajectory_t* traj,
                                    float dt_s,
                                    const float feedback_rads[JOINTNUM],
                                    const float commanded_rads[JOINTNUM])
{
    for (uint8_t i = 0; i < JOINTNUM; i++)
    {
        //连续满足堵转条件traj->stall_time_s才进行计数
        float tracking_error = fabsf(commanded_rads[i] - feedback_rads[i]);
        if (tracking_error <= TRAJECTORY_STALL_ERROR_THRESHOLD_RAD)
        {
            traj->stall_time_s[i] = 0.f;
            traj->stall_ref_rads[i] = feedback_rads[i];
            traj->stall_cmd_ref_rads[i] = commanded_rads[i];
            continue;
        }

        if (fabsf(feedback_rads[i] - traj->stall_ref_rads[i]) > TRAJECTORY_STALL_MOTION_THRESHOLD_RAD)
        {
            traj->stall_time_s[i] = 0.f;
            traj->stall_ref_rads[i] = feedback_rads[i];
            traj->stall_cmd_ref_rads[i] = commanded_rads[i];
            continue;
        }

        if (fabsf(commanded_rads[i] - traj->stall_cmd_ref_rads[i]) < TRAJECTORY_STALL_COMMAND_THRESHOLD_RAD)
        {
            traj->stall_time_s[i] = 0.f;
            traj->stall_ref_rads[i] = feedback_rads[i];
            traj->stall_cmd_ref_rads[i] = commanded_rads[i];
            continue;
        }

        traj->stall_time_s[i] += dt_s;
        if (traj->stall_time_s[i] >= TRAJECTORY_STALL_HOLD_TIME_S)
        {
            //堵转0.8s进入stall_hold
            trajectory_enter_stall_hold(traj, feedback_rads, i);
            return true;
        }
    }
    return false;
}
void trajectory_init(joint_trajectory_t* traj)
{
    if (traj == NULL)
        return;
    memset(traj, 0, sizeof(*traj));
    traj->mode = TRAJECTORY_ATTITUDE_TRANSITION;
    //初始化无效值
    traj->stall_axis = UINT8_MAX;
}
void trajectory_set_mode(joint_trajectory_t *traj, trajectory_attitude_mode_t mode)
{
    if (traj != NULL)
        traj->mode = mode;
}
void trajectory_set_continuous_waypoints(joint_trajectory_t *traj, bool enabled)
{
    if (traj != NULL)
        traj->continuous_waypoints = enabled;
}
//轨迹规划添加waypoint
bool trajectory_add_waypoint(joint_trajectory_t* traj, const float rads[JOINTNUM], float time_to_reach)
{
    if (traj == NULL || rads == NULL || traj->total_points >= MAX_WAYPOINTS || time_to_reach <= 0.0f)
        return false;

    trajectory_copy_rads(traj->waypoints[traj->total_points].rad, rads);
    traj->waypoints[traj->total_points].time_to_reach = time_to_reach;
    traj->total_duration += time_to_reach;
    traj->total_points++;
    return true;
}

void trajectory_start(joint_trajectory_t* traj, const float current_rads[JOINTNUM])
{
    if (traj == NULL || current_rads == NULL || traj->total_points == 0U)
        return;

    for (uint8_t i = 0; i < JOINTNUM; i++)
    {
        traj->current_rads[i] = current_rads[i];
        traj->initial_rads[i] = current_rads[i];
        traj->last_out_rads[i] = current_rads[i];
        traj->stall_ref_rads[i] = current_rads[i];
        traj->stall_cmd_ref_rads[i] = current_rads[i];
        traj->stall_hold_rads[i] = current_rads[i];
        traj->stall_time_s[i] = 0.f;
    }

    if (traj->mode == TRAJECTORY_ATTITUDE_FIXED)
    {
        traj->fixed_attitude[0] = current_rads[4];
        traj->fixed_attitude[1] = current_rads[5];
        traj->fixed_attitude[2] = current_rads[6];
    }

    traj->current_point = 0U;
    traj->current_time = 0.f;
    traj->is_running = true;
    traj->is_stall_hold = false;
    traj->stall_axis = UINT8_MAX;
}

void trajectory_stop(joint_trajectory_t* traj)
{
    if (traj == NULL) return;
    traj->is_running = false;
    traj->is_stall_hold = false;
    traj->stall_axis = UINT8_MAX;
}

static float smooth_step(float t)
{
    if (t <= 0.f) return 0.f;
    if (t >= 1.f) return 1.f;
    return t * t * (3.f - 2.f * t);
}
// tangent待钳位的切线值，delta本次位移，segment_time本段时长
static float clamp_continuous_tangent(float tangent, float delta, float segment_time)
{
    if (segment_time <= 0.f || fabsf(delta) <= 1.0e-6f) return 0.f;
    if ((delta > 0.f && tangent <= 0.f) || (delta < 0.f && tangent >= 0.f)) return 0.f;
    float max_tangent = 1.5f * fabsf(delta) / segment_time;
    if (tangent > max_tangent) return max_tangent;
    if (tangent < -max_tangent) return -max_tangent;
    return tangent;
}

static float continuous_waypoint_sample(const joint_trajectory_t* traj, uint8_t axis, float segment_time, float t)
{
    uint16_t point = traj->current_point;
    float p1 = traj->current_rads[axis];
    float p2 = traj->waypoints[point].rad[axis];
    float delta = p2 - p1;
    float m1 = 0.f;
    float m2 = 0.f;

    if (point > 0U)
    {
        //和上一次的终点再往前推进一个点做差分
        float p0 = (point == 1U) ? traj->initial_rads[axis] : traj->waypoints[point - 2U].rad[axis];
        float prev_time = traj->waypoints[point - 1U].time_to_reach;
        m1 = (p2 - p0) / (prev_time + segment_time);
    }

    m1 = clamp_continuous_tangent(m1, delta, segment_time);
    m2 = clamp_continuous_tangent(m2, delta, segment_time);

    float t2 = t * t;
    float t3 = t2 * t;
    float h00 = 2.0f * t3 - 3.0f * t2 + 1.0f;
    float h10 = t3 - 2.0f * t2 + t;
    float h01 = -2.0f * t3 + 3.0f * t2;
    float h11 = t3 - t2;
    return h00 * p1 + h10 * segment_time * m1 + h01 * p2 + h11 * segment_time * m2;
}

bool trajectory_update(joint_trajectory_t* traj, float dt_s, const float feedback_rads[JOINTNUM], float output[JOINTNUM])
{
    if (traj == NULL || output == NULL || !traj->is_running) return false;
    if (traj->is_stall_hold)
    {
        trajectory_copy_rads(output, traj->stall_hold_rads);
        return true;
    }

    float max_delta = MAX_ANGLE_VELOCITY_RAD_S * dt_s;
    traj->current_time += dt_s;
    float segment_time = traj->waypoints[traj->current_point].time_to_reach;

    if (traj->current_time >= segment_time)
    {
        trajectory_copy_rads(traj ->current_rads, traj->waypoints[traj->current_point].rad);
        traj->current_time -= segment_time;
        traj->current_point++;

        if (traj->current_point >= traj->total_points)
        {
            traj->is_running = false;
            for (uint8_t i = 0U; i<JOINTNUM; i++)
            {
                float raw_rads = traj->current_rads[i];
                float delta = raw_rads - traj->last_out_rads[i];
                if (delta > max_delta)
                    raw_rads = traj->last_out_rads[i] + max_delta;
                else if (delta < -max_delta)
                    raw_rads = traj->last_out_rads[i] - max_delta;

                output[i] = raw_rads;
                traj->last_out_rads[i] = raw_rads;
            }return true;
        }segment_time = traj->waypoints[traj->current_point].time_to_reach;
    }

    float t = traj->current_time / segment_time;
    float factor = smooth_step(t);

    for (uint8_t i = 0U; i<JOINTNUM; i++)
    {
        float start_rad = traj->current_rads[i];
        float end_rad = traj->waypoints[traj->current_point].rad[i];
        float raw_rads;

        if (traj->mode == TRAJECTORY_ATTITUDE_FIXED && i >= 3U)
            //todo:固定后三轴姿态？-answer:没用到，摆设的（
            raw_rads = traj->fixed_attitude[i - 3U];
        else if (traj->continuous_waypoints)
            raw_rads = continuous_waypoint_sample(traj, i, segment_time, t);
        else
            raw_rads = start_rad + (end_rad - start_rad) * factor;

        float delta = raw_rads - traj->last_out_rads[i];
        if (delta > max_delta)
            raw_rads = traj->last_out_rads[i] + max_delta;
        else if (delta < -max_delta)
            raw_rads = traj->last_out_rads[i] - max_delta;

        output[i] = raw_rads;
        traj->last_out_rads[i] = raw_rads;
    }

    if (feedback_rads != NULL && trajectory_check_stall(traj, dt_s, feedback_rads, output))
        trajectory_copy_rads(output, traj->stall_hold_rads);
    return true;
}