#ifndef BR_ARM_CONFIG_H
#define BR_ARM_CONFIG_H
#include <stdint.h>
#include "../../Driver/Motor/DM_J4310/j4310.h"
#include "../../Driver/Motor/RS_Motor/RS_Motor.h"

#define ARM_LARM_INDEX 0U /* 左机械臂索引 */
#define ARM_RARM_INDEX 1U /* 右机械臂索引 */
#define ARM_JOINT_COUNT 5U /* 该宏的机构控制配置 */
#define ARM_GAIN_JOINT_COUNT 4U /* 根部、肩部、肘部和腕部增益开关数量 */

static const float arm_joint_min_deg[2][ARM_JOINT_COUNT] = /* 按左右机械臂索引存储的控制状态 */
{
    {-100.0f, 0.0f, 0.0f, -90.0f, -95.0f},
    {-100.0f, 0.0f, 0.0f, -90.0f, -95.0f}
};

static const float arm_joint_max_deg[2][ARM_JOINT_COUNT] = /* 按左右机械臂索引存储的控制状态 */
{
    {100.0f, 155.0f, 180.0f, 130.0f, 275.0f},
    {100.0f, 155.0f, 180.0f, 130.0f, 275.0f}
};

typedef struct
{
    float root_rs01_kp;
    float root_rs01_kd;
    float shoulder_kp;
    float shoulder_kd;
    float elbow_kp;
    float elbow_kd;
    float wrist_kp;
    float wrist_kd;
    float rotation_kp;
    float rotation_kd;
    float root_m2006_position_kp;
    float root_m2006_position_ki;
    float root_m2006_position_kd;
    float root_m2006_speed_kp;
    float root_m2006_speed_ki;
    float root_m2006_speed_kd;
    float shoulder_damping_kd;
    float elbow_damping_kd;
    uint8_t gain_enable[2][ARM_GAIN_JOINT_COUNT];
} arm_pid_t;

/* 每个关节的五次轨迹时间，单位为秒。 */
typedef struct
{
    float root_m2006_time_s;
    float root_rs01_time_s;
    float big_arm_rs00_time_s;
    float small_arm_rs00_time_s;
    float j4310_time_s;
    float rs05_time_s;
} arm_trajectory_times_t;

typedef struct
{
    arm_trajectory_times_t normal;
    arm_trajectory_times_t pd13_return;
} arm_trajectory_t;

/* 每臂独立启用，四个关节的手动力矩单位均为牛米。 */
typedef struct
{
    uint8_t enable;
    float shoulder_tau_nm;
    float elbow_tau_nm;
    float wrist_tau_nm;
    float rotation_tau_nm;
} arm_manual_tau_t;

/* 仅在机械臂控制模块中分配存储，所有任务共享同一份参数。 */
#ifdef UPPER_CONFIG_IMPLEMENTATION
volatile arm_pid_t arm_pid =
{
    /* 右根部、肩、肘、腕和旋转关节的位置与速度增益。 */
    .root_rs01_kp = 500.0f,
    .root_rs01_kd = 5.0f,
    .shoulder_kp = 100.0f,
    .shoulder_kd = 5.0f,
    .elbow_kp = 100.0f,
    .elbow_kd = 5.0f,
    .wrist_kp = 60.0f,
    .wrist_kd = 1.5f,
    .rotation_kp = 50.0f,
    .rotation_kd = 5.0f,

    /* 左根部电机的位置环和速度环增益。 */
    .root_m2006_position_kp = 70.247779608f,
    .root_m2006_position_ki = 100.359877560f,
    .root_m2006_position_kd = 0.0f,
    .root_m2006_speed_kp = 2.5f,
    .root_m2006_speed_ki = 5.0f,
    .root_m2006_speed_kd = 0.00f,

    /* 上电绑定时设置肩、肘关节的阻尼增益。 */
    .shoulder_damping_kd = 2.0f,
    .elbow_damping_kd = 4.0f,

    /* 两行依次对应左右臂，列顺序为根部、肩、肘、腕。 */
    .gain_enable = {{1U, 1U, 1U, 1U}, {1U, 1U, 1U, 1U}},
};

volatile arm_trajectory_t arm_trajectory =
{
    /* 常规动作。 */
    .normal = {
        .root_m2006_time_s = 1.5f,
        .root_rs01_time_s = 0.5f,
        .big_arm_rs00_time_s = 1.5f,
        .small_arm_rs00_time_s = 1.0f,
        .j4310_time_s = 0.5f,
        .rs05_time_s = 0.0f,
    },
    /* PD13 回程。 */
    .pd13_return = {
        .root_m2006_time_s = 1.5f,
        .root_rs01_time_s = 1.0f,
        .big_arm_rs00_time_s = 2.0f,
        .small_arm_rs00_time_s = 1.5f,
        .j4310_time_s = 1.0f,
        .rs05_time_s = 0.0f,
    },
};

/* 上电默认关闭手动覆盖，各关节力矩初始化为零。 */
volatile arm_manual_tau_t arm_manual_tau[2] =
{
    /* 左机械臂 */
    {
        .enable = 0U,
        .shoulder_tau_nm = 0.0f,
        .elbow_tau_nm = 0.0f,
        .wrist_tau_nm = 0.0f,
        .rotation_tau_nm = 0.0f,
    },

    /* 右机械臂 */
    {
        .enable = 0U,
        .shoulder_tau_nm = 0.0f,
        .elbow_tau_nm = 0.0f,
        .wrist_tau_nm = 0.0f,
        .rotation_tau_nm = 0.0f,
    },
};
#else
extern volatile arm_pid_t arm_pid;
extern volatile arm_trajectory_t arm_trajectory;
extern volatile arm_manual_tau_t arm_manual_tau[2];
#endif

extern rs_motor_t rs00_larm[2], rs00_rarm[2]; /* 机械臂对应关节控制参数 */
extern rs_motor_t rs05_larm, rs05_rarm; /* 机械臂对应关节控制参数 */
extern j4310_t j4310_larm, j4310_rarm; /* 机械臂对应关节控制参数 */
extern rs_motor_t rs01_rarm; /* 机械臂对应关节控制参数 */

void configure_motor_gains(void);

#endif
