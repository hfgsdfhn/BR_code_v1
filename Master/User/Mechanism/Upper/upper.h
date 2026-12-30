#ifndef MECHANISM_UPPER_H
#define MECHANISM_UPPER_H
#include "../../Algorithm/Gravity/gravity.h"
#include "arm_config.h"
#include "../../Driver/Motor/DM_J4310/j4310.h"
#include "../../Driver/Motor/DJI_Motor/DJI_Motor.h"
#include "../../Driver/Motor/RS_Motor/RS_Motor.h"
#include "bsp_can.h"
#include <stdbool.h>
#include <stdint.h>

#define ARM_OVERTEMP_PROTECTION_ENABLED 0U
#define ARM_OVERTEMP_TRIP_TEMPERATURE_C 70.0f
#define ARM_OVERTEMP_CLEAR_TEMPERATURE_C 65.0f
#define ucup 0U
#define dcup 1U

/* 每臂仅连接一种根部电机，未连接的指针为空。 */
typedef struct
{
    m2006_t *M2006;
    rs_motor_t *RS01;
    rs_motor_t *RS00; /* 下标零为肩部，下标一为肘部。 */
    j4310_t *J4310;
    rs_motor_t *RS05;
} arm_motors_t;

typedef enum
{
    ARM_MODE_STOP = 0, /* 关节停止输出 */
    ARM_MODE_DAMPING, /* 关节阻尼控制 */
    ARM_MODE_SPEED, /* 关节速度控制 */
    ARM_MODE_POSITION, /* 关节位置控制 */
    ARM_MODE_MIT /* 关节 MIT 力矩控制 */
} arm_mode_t;

typedef enum
{
    ARM_TEMP_NORMAL = 0, /* 正常控制 */
    ARM_TEMP_RETURN,     /* 按恢复轨迹返回预设姿态 */
    ARM_TEMP_DAMPING     /* 到位或超时后保持阻尼，等待冷却 */
} arm_temp_phase_t;

extern volatile arm_mode_t arm_mode[2][ARM_JOINT_COUNT];
/* 左根部电流指令与生成时刻，供发送任务读取。 */
extern volatile int16_t upper_larm_command_current;
extern volatile uint32_t upper_larm_command_tick;

typedef struct
{
    volatile uint8_t online;
    volatile uint32_t last_tick;
    volatile int16_t joint_mrad[ARM_JOINT_COUNT], speed_centi_rad_s[ARM_JOINT_COUNT], torque_centi_nm[ARM_JOINT_COUNT],
        temperature_c[ARM_JOINT_COUNT];
    volatile uint16_t fault[ARM_JOINT_COUNT], frame_count;
    volatile bool gravity_ready;
    volatile float gravity_tau_nm[ARM_JOINT_COUNT];
} upper_board_t;
typedef struct
{
    upper_board_t board[2];
} upper_t;

extern volatile float arm_feedback_angle[2][ARM_JOINT_COUNT]; /* 按执行器和关节索引存储的反馈角度 */
/* 末端坐标以根部电机为原点，单位为厘米。 */
extern volatile float arm_end_position_world[2][3];
extern volatile float arm_end_target_world[2][3];

/* 每条机械臂可独立启用逆解和末端竖直约束。 */
extern volatile uint8_t arm_ik_enable[2];
extern volatile uint8_t arm_ik_vertical_enabled[2];
extern volatile float arm_ik_a4_target_deg[2]; /* 左右机械臂IK姿态A4目标角，单位度 */
extern volatile uint8_t arm_ik_second_rs00_prefer_small[2];

extern upper_t upper_state;
extern m2006_t m2006_larm;
extern rs_motor_t rs00_larm[2], rs00_rarm[2];
extern rs_motor_t rs05_larm, rs05_rarm;
extern j4310_t j4310_larm, j4310_rarm;
extern rs_motor_t rs01_rarm;

void Upper_BindMotors(upper_t *upper);
void Upper_OnFrame(upper_t *upper, const can_frame_t *frame);
void Upper_Service(uint32_t now);

float Upper_ClampJointTarget(uint8_t arm, arm_joint_t joint, float degrees);

void Upper_SetArmIKFixedTarget(uint8_t arm, bool enable);
void Upper_SetArmPD13ReturnTrajectory(uint8_t arm, bool enable);
bool Upper_IsArmIKTargetReachable(uint8_t arm, const volatile float target_cm[3]);
void Upper_SetArmIKTarget(uint8_t arm, float x_cm, float y_cm, float z_cm);
void Upper_SetArmIKEnabled(uint8_t arm, bool enable);
void Upper_ClearArmIKHold(uint8_t arm);
void Upper_SetArmIKTrajectoryBypass(uint8_t arm, bool bypass);
void Upper_RequestArmIKHold(uint8_t arm);
void Upper_SetArmIKJog(uint8_t arm, uint8_t positive_axes, uint8_t negative_axes);

#define ARM_IK_JOG_SPEED_CM_S 30.0f
#define ARM_IK_PITCH_SPEED_RAD_S (30.0f * ARM_DEG_TO_RAD)
#endif
