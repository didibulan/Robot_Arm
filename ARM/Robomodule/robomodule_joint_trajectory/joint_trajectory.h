//
// Created by didib on 2026/9/30.
//

#ifndef MINIARM_TEST_JOINT_TRAJECTORY_H
#define MINIARM_TEST_JOINT_TRAJECTORY_H
#include "stdbool.h"
#include "robot_config.h"
#include "math.h"
#define MAX_WAYPOINTS 50
typedef enum {
    TRAJECTORY_ATTITUDE_FIXED = 0,  //姿态固定模式
    TRAJECTORY_ATTITUDE_TRANSITION  //姿态过渡模式
} trajectory_attitude_mode_t;

typedef struct {
    float rad[JOINTNUM];
    float time_to_reach;
} trajectory_waypoint_t;

typedef struct {
    trajectory_waypoint_t waypoints[MAX_WAYPOINTS];
    uint16_t current_point;
    uint16_t total_points;
    float current_time;
    float total_duration;
    bool is_running;
    trajectory_attitude_mode_t mode;
    float current_rads[JOINTNUM];
    float initial_rads[JOINTNUM];
    float last_out_rads[JOINTNUM];
    float fixed_attitude[3];
    float stall_ref_rads[JOINTNUM];
    float stall_cmd_ref_rads[JOINTNUM];
    float stall_hold_rads[JOINTNUM];
    float stall_time_s[JOINTNUM];
    bool is_stall_hold;
    uint8_t stall_axis;
    bool continuous_waypoints;
} joint_trajectory_t;

extern volatile bool g_joint_trajectory_safety_hold;

void trajectory_start(joint_trajectory_t* traj, const float current_rads[JOINTNUM]);
bool trajectory_add_waypoint(joint_trajectory_t* traj, const float rads[JOINTNUM], float time_to_reach);
void trajectory_set_continuous_waypoints(joint_trajectory_t *traj, bool enabled);
void trajectory_set_mode(joint_trajectory_t *traj, trajectory_attitude_mode_t mode);
void trajectory_init(joint_trajectory_t *traj);
bool trajectory_update(joint_trajectory_t* traj, float dt_s, const float feedback_rads[JOINTNUM], float output[JOINTNUM]);
#endif //MINIARM_TEST_JOINT_TRAJECTORY_H