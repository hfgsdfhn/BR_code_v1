
#ifndef ARM_TASK_H
#define ARM_TASK_H
#include "../Mechanism/Upper/upper.h"
#include "../Peripheral/CAN/bsp_can.h"

#include <stdbool.h>
#include <stdint.h>

/* USART10 → 上位机 二进制帧参数（帧格式见 arm_task.c） */
#define ARM_LINK_MASK        0x03u
#define ARM_LINK_PERIOD_MS   5u
#define ARM_LINK_PAYLOAD_LEN (1u + 2u * ARM_JOINT_COUNT * 2u)
#define ARM_LINK_FRAME_MAX   32u

/* USART10 → 无线 DAPLink → 上位机：把两臂关节角打包成二进制帧发出 */
void Arm_LinkTxService(uint32_t now_ms);
extern volatile uint8_t gpio_pb6;
extern volatile uint8_t gpio_pb7;
extern volatile uint8_t gpio_pd7;
extern volatile uint8_t gpio_pd1;
extern volatile uint8_t gpio_pd3;
extern volatile uint8_t gpio_pd4;
extern volatile uint8_t gpio_pd5;
extern volatile uint8_t arm_low_low_mode_enable;
/* 0: powered and damping, 1: powered and control mode. */
extern volatile uint8_t arm_enable;
extern volatile uint8_t arm_debug_ik_success[2];
extern volatile uint8_t arm_debug_target_source[2];
extern volatile uint8_t arm_debug_online[2];
extern volatile uint8_t arm_debug_ik_target_valid[2];
/* PA6 高 + PA5 低 模式下的光电检测结果（1=检测到触发，只检测不动作）。 */
extern volatile uint8_t arm_photo_triggered;
extern volatile uint32_t arm_photo_edge_count;

extern volatile float arm_pose_pd11[2][ARM_JOINT_COUNT];
extern volatile float arm_pose_pd13[2][ARM_JOINT_COUNT];
extern volatile float arm_pose_pd13_1[2][ARM_JOINT_COUNT];
extern volatile float arm_pose_pd13_2[2][ARM_JOINT_COUNT];
extern volatile float arm_pose_pd14[2][ARM_JOINT_COUNT];
extern volatile float arm_pose_pd15[2][ARM_JOINT_COUNT];
extern volatile float arm_pose_pd15_1[2][ARM_JOINT_COUNT];
extern volatile float xarm_pose_pd13[2][ARM_JOINT_COUNT];
extern volatile float xarm_pose_pd13_1[2][ARM_JOINT_COUNT];
extern volatile float xarm_pose_pd13_2[2][ARM_JOINT_COUNT];

extern volatile float xarm_pose_pd13_3[2][ARM_JOINT_COUNT];
extern volatile float xarm_pose_pd13_4[2][ARM_JOINT_COUNT];
extern volatile float xarm_pose_pd13_5[2][ARM_JOINT_COUNT];
extern volatile float xarm_pose_pd15[2][ARM_JOINT_COUNT];
extern volatile float xarm_pose_pd15_1[2][ARM_JOINT_COUNT];


extern volatile uint8_t arm_joint_zero_calibration[2][5];

void Arm_ApplyDualPose(const volatile float left_pose[ARM_JOINT_COUNT], const volatile float right_pose[ARM_JOINT_COUNT]);
void Arm_StartXarmPd13Transition(void);
uint8_t Arm_IsXarmPd13TransitionActive(void);
void Arm_ApplyDualElbowPose(const volatile float left_pose[ARM_JOINT_COUNT], const volatile float right_pose[ARM_JOINT_COUNT]);
void Arm_ApplySinglePose(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT]);
void Arm_ApplyDualPosePreserveRotation(const volatile float left_pose[ARM_JOINT_COUNT], const volatile float right_pose[ARM_JOINT_COUNT]);
void Arm_ApplyDualPoseRotation(float left_rotation, float right_rotation);
/* 只设置单个关节的目标角，保持该关节现有控制模式 */
bool Arm_ApplyJointTargetDegrees(uint8_t arm, arm_joint_t joint, float degrees);
/* 自动模式：以当前末端坐标为起点进入/退出 IK（a4 垂直于地面），以及末端点动 */
void Arm_AutoEnterIK(uint8_t arm);
void Arm_AutoExitIK(uint8_t arm);
void Arm_AutoSetIKJog(uint8_t arm, uint8_t positive_axes, uint8_t negative_axes);
void Arm_AutoSetIKVertical(uint8_t arm, bool enable);

void Arm_TaskInit(void);
void Arm_TaskStop(void);
void Arm_Task(void *argument);
void Arm_OnFrame(const can_frame_t *frame);
bool Arm_TxQueueInit(void);

#endif
