
#ifndef ARM_TASK_H
#define ARM_TASK_H /* 机械臂对应关节控制参数 */
#include "../Mechanism/Upper/upper.h"
#include "../Peripheral/CAN/bsp_can.h"

#include <stdbool.h>
#include <stdint.h>


#define ARM_REACH_TOLERANCE_DEG 1.0f /* 机械臂对应关节控制参数 */


#define ARM_LINK_MASK        0x03u /* 机械臂对应关节控制参数 */
#define ARM_LINK_PERIOD_MS   5u /* 机械臂对应关节控制参数 */
#define ARM_LINK_PAYLOAD_LEN (1u + 2u * ARM_JOINT_COUNT * 2u) /* 机械臂对应关节控制参数 */
#define ARM_LINK_FRAME_MAX   32u /* 执行器运动范围或安全限制 */


void Arm_LinkTxService(uint32_t now_ms);
extern volatile uint8_t gpio_pb6; /* PB6 引脚输出状态 */
extern volatile uint8_t gpio_pb7; /* PB7 引脚输出状态 */
extern volatile uint8_t gpio_pd7; /* PD7 引脚输出状态 */
extern volatile uint8_t gpio_pd1; /* PD1 引脚输出状态 */
extern volatile uint8_t gpio_pd3; /* PD3 引脚输出状态 */
extern volatile uint8_t gpio_pd4; /* PD4 引脚输出状态 */
extern volatile uint8_t gpio_pd5; /* PD5 引脚输出状态 */
extern volatile uint8_t arm_low_low_mode_enable; /* 功能使能或流程状态标志 */

extern volatile uint8_t arm_enable; /* 功能使能或流程状态标志 */
extern volatile float arm_target[2][ARM_JOINT_COUNT]; /* 机械臂各关节当前目标角度 */
extern volatile uint8_t arm_debug_ik_success[2]; /* 运行调试诊断状态 */
extern volatile uint8_t arm_debug_target_source[2]; /* 执行器目标位置或末端目标坐标 */
extern volatile uint8_t arm_debug_online[2]; /* 运行调试诊断状态 */
extern volatile uint8_t arm_debug_ik_target_valid[2]; /* 执行器目标位置或末端目标坐标 */

extern volatile uint8_t arm_photo_triggered; /* 机械臂对应关节控制参数 */
extern volatile uint32_t arm_photo_edge_count; /* 机械臂对应关节控制参数 */

extern volatile float arm_pose_pd11[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float arm_pose_pd13[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float arm_pose_pd13_1[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float arm_pose_pd13_2[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float arm_pose_pd14[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float arm_pose_pd15[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float arm_pose_pd15_1[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float xarm_pose_pd13[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float xarm_pose_pd13_1[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float xarm_pose_pd13_2[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */

extern volatile float xarm_pose_pd13_3[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float xarm_pose_pd13_4[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float xarm_pose_pd15[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float xarm_pose_pd15_1[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */


extern volatile uint8_t arm_joint_zero_calibration[2][5]; /* 按执行器和关节索引存储的零点标定状态 */

void Arm_ApplyDualPose(const volatile float left_pose[ARM_JOINT_COUNT], const volatile float right_pose[ARM_JOINT_COUNT]);
void Arm_ApplyDualPoseMIT(const volatile float left_pose[ARM_JOINT_COUNT], const volatile float right_pose[ARM_JOINT_COUNT]);
void Arm_ApplySinglePoseMIT(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT]);
void Arm_ApplySingleShoulderPose(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT]);
void Arm_ApplySinglePoseExceptShoulder(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT]);
void Arm_HandleAutoLowPa8Press(void);
void Arm_StartXarmPd13Transition(void);
void Arm_StartXarmPd13FinalPose(void);
void Arm_StartXarmPd13Pose4Only(void);
uint8_t Arm_IsXarmPd13TransitionActive(void);
void Arm_ApplyDualElbowPose(const volatile float left_pose[ARM_JOINT_COUNT], const volatile float right_pose[ARM_JOINT_COUNT]);
void Arm_ApplySinglePose(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT]);
void Arm_ApplySinglePosePreserveRotation(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT]);
void Arm_ApplyDualPosePreserveRotation(const volatile float left_pose[ARM_JOINT_COUNT], const volatile float right_pose[ARM_JOINT_COUNT]);
void Arm_ApplyDualPoseRotation(float left_rotation, float right_rotation);

bool Arm_ApplyJointTargetDegrees(uint8_t arm, arm_joint_t joint, float degrees);

void Arm_AutoEnterIK(uint8_t arm);
void Arm_AutoExitIK(uint8_t arm);
void Arm_AutoSetIKJog(uint8_t arm, uint8_t positive_axes, uint8_t negative_axes);
void Arm_AutoSetIKVertical(uint8_t arm, bool enable);

void Arm_TaskInit(void);
void Arm_TaskStop(void);
void Arm_Task(void *argument);
void Arm_OnFrame(const can_frame_t *frame);
bool Arm_TxQueueInit(void);

#define ARM_PAIR_PULSE_MS 100U /* 机械臂对应关节控制参数 */

#define ARM_STAGED_SHOULDER_LEAD_MS 200U /* 机械臂对应关节控制参数 */
#define ARM_PD13_SHOULDER_LEAD_MS 500U /* 机械臂对应关节控制参数 */
#define ARM_POSE_REACH_TIMEOUT_MS 1500U /* 机械臂预设姿态关节角数组 */

#endif
