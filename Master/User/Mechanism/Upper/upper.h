#ifndef MECHANISM_UPPER_H
#define MECHANISM_UPPER_H /* 与 MECHANISM_UPPER_H 对应的控制或状态参数 */
#include "../../Algorithm/Gravity/gravity.h"
#include "arm_config.h"
#include "../../Driver/Motor/DM_J4310/j4310.h"
#include "../../Driver/Motor/DJ_M2006/m2006.h"
#include "../../Driver/Motor/DJ_M3508/m3508.h"
#include "../../Driver/Motor/RS_00/rs00.h"
#include "../../Driver/Motor/RS_01/rs01.h"
#include "../../Driver/Motor/RS_05/rs05.h"
#include "bsp_can.h"
#include <stdbool.h>
#include <stdint.h>

#define ARM_OVERTEMP_PROTECTION_ENABLED 0U /* 功能使能或流程状态标志 */
#define ARM_OVERTEMP_TRIP_TEMPERATURE_C 70.0f /* 机械臂对应关节控制参数 */
#define ARM_OVERTEMP_CLEAR_TEMPERATURE_C 65.0f /* 机械臂对应关节控制参数 */
#define larm ARM_LARM_INDEX /* 机械臂对应关节控制参数 */
#define rarm ARM_RARM_INDEX /* 机械臂对应关节控制参数 */
#define ucup 0U /* 杯体机构执行器控制参数 */
#define dcup 1U /* 杯体机构执行器控制参数 */
#define ARM1_BOARD_INDEX ARM_LARM_INDEX /* 机械臂对应关节控制参数 */
#define ARM2_BOARD_INDEX ARM_RARM_INDEX /* 机械臂对应关节控制参数 */
#define ARM_DEG_TO_RAD 0.017453292519943295f /* 机械臂对应关节控制参数 */
#define ARM_RAD_TO_DEG 57.29577951308232f /* 机械臂对应关节控制参数 */

typedef enum
{
    ARM_MODE_STOP = 0, /* 关节停止输出 */
    ARM_MODE_DAMPING, /* 关节阻尼控制 */
    ARM_MODE_SPEED, /* 关节速度控制 */
    ARM_MODE_POSITION, /* 关节位置控制 */
    ARM_MODE_MIT /* 关节 MIT 力矩控制 */
} arm_mode_t;

extern volatile arm_mode_t arm_mode[2][ARM_JOINT_COUNT]; /* 按左右机械臂索引存储的控制状态 */
extern volatile int16_t upper_larm_command_current; /* 机械臂对应关节控制参数 */
extern volatile uint32_t upper_larm_command_tick; /* 动作定时基准或截止时间 */

typedef struct { float RS05; /* 旋转关节角度 */ float J4310; /* 腕部关节角度 */ float RS00_2; /* 肘部关节角度 */ float RS00_1; /* 肩部关节角度 */ float Root; /* 根部关节角度 */ } Arm_Pos;
typedef struct { rs05_t *rotation; j4310_t *wrist; rs00_t *elbow; rs00_t *shoulder; m2006_t *left_root; rs01_t *right_root; } arm_group_t;
typedef struct { volatile uint8_t online; volatile uint32_t last_tick; volatile int16_t joint_mrad[ARM_JOINT_COUNT], speed_centi_rad_s[ARM_JOINT_COUNT], torque_centi_nm[ARM_JOINT_COUNT], temperature_c[ARM_JOINT_COUNT]; volatile uint16_t fault[ARM_JOINT_COUNT], frame_count; volatile bool gravity_ready; volatile float gravity_tau_nm[ARM_JOINT_COUNT]; } upper_board_t;
typedef struct { arm_group_t arm[2]; upper_board_t board[2]; } upper_t;

extern volatile float arm_feedback_angle[2][ARM_JOINT_COUNT]; /* 按执行器和关节索引存储的反馈角度 */
extern volatile float arm_end_position_world[2][3]; /* 按左右机械臂索引存储的根部电机坐标反馈位置 */
extern volatile float arm_end_target_world[2][3]; /* 按左右机械臂索引存储的根部电机坐标目标位置 */
extern volatile uint8_t arm_ik_enable[2]; /* 功能使能或流程状态标志 */
extern volatile uint8_t arm_ik_vertical_enabled[2]; /* 功能使能或流程状态标志 */
extern volatile float arm_ik_a4_target_deg[2]; /* 左右机械臂IK姿态A4目标角，单位度 */
void Upper_SetArmIKRotationBase(uint8_t arm, float degrees);
void Upper_SetArmIKFixedTarget(uint8_t arm, bool enable);
void Upper_SetArmPA8ReturnTrajectory(uint8_t arm, bool enable);
void Upper_SetArmPD13ReturnTrajectory(uint8_t arm, bool enable);
bool Upper_IsArmIKTargetReachable(uint8_t arm, const volatile float target_cm[3]);
extern volatile uint8_t arm_ik_second_rs00_prefer_small[2]; /* 机械臂对应关节控制参数 */
extern upper_t upper_state; /* 与 upper_state 对应的控制或状态参数 */
extern Arm_Pos Arm_larm, Arm_rarm; /* 机械臂对应关节控制参数 */
extern m2006_t m2006_larm; /* 机械臂对应关节控制参数 */
extern rs00_t rs00_larm[2], rs00_rarm[2]; /* 机械臂对应关节控制参数 */
extern rs05_t rs05_larm, rs05_rarm; /* 机械臂对应关节控制参数 */
extern j4310_t j4310_larm, j4310_rarm; /* 机械臂对应关节控制参数 */
extern rs01_t rs01_rarm; /* 机械臂对应关节控制参数 */

extern volatile uint8_t larm_manual_tau_enable; /* 关节前馈力矩或力矩控制参数 */
extern volatile float larm_shoulder_tau_nm; /* 关节前馈力矩或力矩控制参数 */
extern volatile float larm_elbow_tau_nm; /* 关节前馈力矩或力矩控制参数 */
extern volatile float larm_wrist_tau_nm; /* 关节前馈力矩或力矩控制参数 */
extern volatile float larm_rotation_tau_nm; /* 关节前馈力矩或力矩控制参数 */
extern volatile uint8_t rarm_manual_tau_enable; /* 关节前馈力矩或力矩控制参数 */
extern volatile float rarm_shoulder_tau_nm; /* 关节前馈力矩或力矩控制参数 */
extern volatile float rarm_elbow_tau_nm; /* 关节前馈力矩或力矩控制参数 */
extern volatile float rarm_wrist_tau_nm; /* 关节前馈力矩或力矩控制参数 */
extern volatile float rarm_rotation_tau_nm; /* 关节前馈力矩或力矩控制参数 */

void Upper_BindMotors(upper_t *upper);
void Upper_OnFrame(upper_t *upper, const can_frame_t *frame);
void Upper_Service(uint32_t now);
bool Upper_IsArmOvertemperature(uint8_t arm);

typedef enum { ARM_JOINT_ROOT /* 根部关节 */, ARM_JOINT_SHOULDER /* 肩部关节 */, ARM_JOINT_ELBOW /* 肘部关节 */, ARM_JOINT_WRIST /* 腕部关节 */, ARM_JOINT_ROTATION /* 旋转关节 */ } arm_joint_t;
float Upper_ClampJointTarget(uint8_t arm, arm_joint_t joint, float degrees);
bool Upper_SetJointMIT(uint8_t arm, arm_joint_t joint, float tau_nm, float output_degrees);
bool Upper_SetJointModeTarget(uint8_t arm, arm_joint_t joint, arm_mode_t mode, float target_degrees);
bool Upper_SetJointDegrees(uint8_t arm, arm_joint_t joint, float degrees);
void Upper_QueueArmPositions(bool enable);
void Upper_SetArmIKTarget(uint8_t arm, float x_cm, float y_cm, float z_cm);
void Upper_SetArmIKEnabled(uint8_t arm, bool enable);
void Upper_ClearArmIKHold(uint8_t arm);
void Upper_SetArmIKTrajectoryBypass(uint8_t arm, bool bypass);
void Upper_RequestArmIKHold(uint8_t arm);
void Upper_SetArmIKJog(uint8_t arm, uint8_t positive_axes, uint8_t negative_axes);
bool apply_arm(uint8_t arm, uint8_t joint_index, float target_degrees);
bool apply_cup(uint8_t cup, uint8_t index, float target_degrees);

#define ARM_IK_JOG_SPEED_CM_S 30.0f /* 执行器速度参数 */

#define ARM_IK_PITCH_SPEED_RAD_S (30.0f * ARM_DEG_TO_RAD) /* 执行器速度参数 */
#endif
