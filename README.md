# Robot_Arm
## 工程移植
移植这个工程一共要修改哪些地方？
1. 宏定义#define JOINTNUM 7U
2. 电机注册数组DmMotorInstance_s* motor_devices_motor_dm_instance_s[JOINTNUM] = {NULL};
3. 结构体及用到它的所有枚举处master_axis_feedback_rad_t
4. 结构体及用到它的所有枚举处sample_pose_rad_t（把后两个都注释掉，对着报错改，改完倒数第二个解注释）
5. 枚举器及用到它的所有地方master_dm_axis_e
6. 函数required_valid_mask
7. 轨迹规划函数trajectory_start
  traj->fixed_attitude[0] = current_rads[3];
  traj->fixed_attitude[1] = current_rads[4];
  traj->fixed_attitude[2] = current_rads[5];