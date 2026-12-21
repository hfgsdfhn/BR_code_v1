
#ifndef BR_ARM_CONFIG_H
#define BR_ARM_CONFIG_H /* 该宏的机构控制配置 */
#include "../../Driver/Motor/DM_J4310/j4310.h"
#include "../../Driver/Motor/RS_00/rs00.h"
#include "../../Driver/Motor/RS_01/rs01.h"
#include "../../Driver/Motor/RS_05/rs05.h"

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
    {100.0f, 160.0f, 180.0f, 180.0f, 275.0f},
    {100.0f, 160.0f, 180.0f, 180.0f, 275.0f}
};

#define BR_ROOT_M2006_TRAJECTORY_TIME_S 1.5f /* 根部 M2006 轨迹规划时间 */
#define BR_ROOT_RS01_TRAJECTORY_TIME_S 0.5f /* 根部 RS01 轨迹规划时间 */
#define BR_BIG_ARM_RS00_TRAJECTORY_TIME_S 1.5f /* 大臂 RS00 轨迹规划时间 */
#define BR_SMALL_ARM_RS00_TRAJECTORY_TIME_S 1.0f /* 小臂 RS00 轨迹规划时间 */
#define BR_J4310_TRAJECTORY_TIME_S 0.5f /* J4310 轨迹规划时间 */
#define BR_RS05_TRAJECTORY_TIME_S 0.0f /* RS05 轨迹规划时间 */

#define BR_PA8_RETURN_ROOT_M2006_TRAJECTORY_TIME_S 1.5f /* PA8回位根部M2006轨迹规划时间 */
#define BR_PA8_RETURN_ROOT_RS01_TRAJECTORY_TIME_S 1.0f /* PA8回位根部RS01轨迹规划时间 */
#define BR_PA8_RETURN_BIG_ARM_RS00_TRAJECTORY_TIME_S 2.0f /* PA8回位大臂RS00轨迹规划时间 */
#define BR_PA8_RETURN_SMALL_ARM_RS00_TRAJECTORY_TIME_S 1.5f /* PA8回位小臂RS00轨迹规划时间 */
#define BR_PA8_RETURN_J4310_TRAJECTORY_TIME_S 1.0f /* PA8回位J4310轨迹规划时间 */
#define BR_PA8_RETURN_RS05_TRAJECTORY_TIME_S 0.0f /* PA8回位RS05轨迹规划时间 */

#define BR_ROOT_RS01_KP 500.0f /* 根部 RS01 MIT KP 增益 */
#define BR_ROOT_RS01_KD 5.0f /* 根部 RS01 MIT KD 增益 */
#define BR_SHOULDER_KP 100.0f /* 肩部关节 MIT KP 增益 */
#define BR_SHOULDER_KD 5.0f /* 肩部关节 MIT KD 增益 */
#define BR_ELBOW_KP 100.0f /* 肘部关节 MIT KP 增益 */
#define BR_ELBOW_KD 5.0f /* 肘部关节 MIT KD 增益 */
#define BR_WRIST_KP 60.0f /* 腕部关节 MIT KP 增益 */
#define BR_WRIST_KD 1.5f /* 腕部关节 MIT KD 增益 */
#define BR_ROTATION_KP 50.0f /* 旋转关节 MIT KP 增益 */
#define BR_ROTATION_KD 5.0f /* 旋转关节 MIT KD 增益 */
#define BR_ROOT_M2006_POSITION_KP 70.247779608f /* 根部 M2006 位置环 KP 增益 */
#define BR_ROOT_M2006_POSITION_KI 100.359877560f /* 根部 M2006 位置环 KI 增益 */
#define BR_ROOT_M2006_POSITION_KD 0.01f /* 根部 M2006 位置环 KD 增益 */
#define BR_ROOT_M2006_SPEED_KP 3.0f /* 根部 M2006 速度环 KP 增益 */
#define BR_ROOT_M2006_SPEED_KI 5.0f /* 根部 M2006 速度环 KI 增益 */
#define BR_ROOT_M2006_SPEED_KD 0.001f /* 根部 M2006 速度环 KD 增益 */

typedef enum
{
    ARM_PREPARE = 0U, /* 流程准备阶段 */
    ARM_LFIRST_CATCH, /* 抓取动作阶段 */
    ARM_LFIRST_PLACE, /* 放置动作阶段 */
    ARM_LSECOND_CATCH, /* 抓取动作阶段 */
    ARM_LSECOND_PLACE, /* 放置动作阶段 */
    ARM_LTHIRD_CATCH, /* 抓取动作阶段 */
    ARM_LTHIRD_PLACE, /* 放置动作阶段 */
    ARM_RFIRST_CATCH, /* 抓取动作阶段 */
    ARM_RFIRST_PLACE, /* 放置动作阶段 */
    ARM_RSECOND_CATCH, /* 抓取动作阶段 */
    ARM_RSECOND_PLACE, /* 放置动作阶段 */
    ARM_RTHIRD_CATCH, /* 抓取动作阶段 */
    ARM_RTHIRD_PLACE, /* 放置动作阶段 */
    ARM_END /* 机械臂动作阶段 */
} Arm_act_t;

extern volatile float br_root_m2006_trajectory_time_s; /* 执行器轨迹规划时间 */
extern volatile float br_root_rs01_trajectory_time_s; /* 执行器轨迹规划时间 */
extern volatile float br_big_arm_rs00_trajectory_time_s; /* 执行器轨迹规划时间 */
extern volatile float br_small_arm_rs00_trajectory_time_s; /* 执行器轨迹规划时间 */
extern volatile float br_j4310_trajectory_time_s; /* 执行器轨迹规划时间 */
extern volatile float br_rs05_trajectory_time_s; /* 执行器轨迹规划时间 */
extern volatile float br_shoulder_kp; /* 对应执行器 PID 控制增益 */
extern volatile float br_shoulder_kd; /* 对应执行器 PID 控制增益 */
extern volatile float br_elbow_kp; /* 对应执行器 PID 控制增益 */
extern volatile float br_elbow_kd; /* 对应执行器 PID 控制增益 */
extern volatile float br_wrist_kp; /* 对应执行器 PID 控制增益 */
extern volatile float br_wrist_kd; /* 对应执行器 PID 控制增益 */
extern volatile float br_rotation_kp; /* 对应执行器 PID 控制增益 */
extern volatile float br_rotation_kd; /* 对应执行器 PID 控制增益 */
extern volatile float br_root_rs01_kp; /* 对应执行器 PID 控制增益 */
extern volatile float br_root_rs01_kd; /* 对应执行器 PID 控制增益 */
extern volatile float br_root_m2006_position_kp; /* 对应执行器 PID 控制增益 */
extern volatile float br_root_m2006_position_ki; /* 对应执行器 PID 控制增益 */
extern volatile float br_root_m2006_position_kd; /* 对应执行器 PID 控制增益 */
extern volatile float br_root_m2006_speed_kp; /* 执行器速度参数 */
extern volatile float br_root_m2006_speed_ki; /* 执行器速度参数 */
extern volatile float br_root_m2006_speed_kd; /* 执行器速度参数 */
extern volatile uint8_t arm_motor_gain_enable[2][ARM_GAIN_JOINT_COUNT]; /* 左右机械臂各关节增益开关 */
#define BR_LEFT_ROOT_JOINT_PER_OUTPUT 1.0f /* 左臂根部关节输出角度换算比例 */

#define BR_LEFT_ROOT_START_RAD 0.0f /* 左臂根部 M2006 启动零位角度 */

#define BR_LEFT_ROOT_NM_PER_A 0.0f /* 左臂根部 M2006 电流到力矩换算系数 */

extern rs00_t rs00_larm[2], rs00_rarm[2]; /* 机械臂对应关节控制参数 */
extern rs05_t rs05_larm, rs05_rarm; /* 机械臂对应关节控制参数 */
extern j4310_t j4310_larm, j4310_rarm; /* 机械臂对应关节控制参数 */
extern rs01_t rs01_rarm; /* 机械臂对应关节控制参数 */

static inline void configure_motor_gains(void)
{
    float left_gain = arm_motor_gain_enable[ARM_LARM_INDEX][0] != 0U ? 1.0f : 0.0f;
    float right_gain = arm_motor_gain_enable[ARM_RARM_INDEX][0] != 0U ? 1.0f : 0.0f;
    rs01_rarm.mit_kp = br_root_rs01_kp * right_gain;
    rs01_rarm.mit_kd = br_root_rs01_kd * right_gain;

    left_gain = arm_motor_gain_enable[ARM_LARM_INDEX][1] != 0U ? 1.0f : 0.0f;
    right_gain = arm_motor_gain_enable[ARM_RARM_INDEX][1] != 0U ? 1.0f : 0.0f;
    rs00_larm[0].mit_kp = br_shoulder_kp * left_gain;
    rs00_larm[0].mit_kd = br_shoulder_kd * left_gain;
    rs00_rarm[0].mit_kp = br_shoulder_kp * right_gain;
    rs00_rarm[0].mit_kd = br_shoulder_kd * right_gain;

    left_gain = arm_motor_gain_enable[ARM_LARM_INDEX][2] != 0U ? 1.0f : 0.0f;
    right_gain = arm_motor_gain_enable[ARM_RARM_INDEX][2] != 0U ? 1.0f : 0.0f;
    rs00_larm[1].mit_kp = br_elbow_kp * left_gain;
    rs00_larm[1].mit_kd = br_elbow_kd * left_gain;
    rs00_rarm[1].mit_kp = br_elbow_kp * right_gain;
    rs00_rarm[1].mit_kd = br_elbow_kd * right_gain;

    left_gain = arm_motor_gain_enable[ARM_LARM_INDEX][3] != 0U ? 1.0f : 0.0f;
    right_gain = arm_motor_gain_enable[ARM_RARM_INDEX][3] != 0U ? 1.0f : 0.0f;
    j4310_larm.mit_kp = br_wrist_kp * left_gain;
    j4310_larm.mit_kd = br_wrist_kd * left_gain;
    j4310_rarm.mit_kp = br_wrist_kp * right_gain;
    j4310_rarm.mit_kd = br_wrist_kd * right_gain;
    rs05_larm.mit_kp = br_rotation_kp;
    rs05_larm.mit_kd = br_rotation_kd;
    rs05_rarm.mit_kp = br_rotation_kp;
    rs05_rarm.mit_kd = br_rotation_kd;
}

#endif
