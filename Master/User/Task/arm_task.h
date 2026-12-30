
#ifndef ARM_TASK_H
#define ARM_TASK_H /* 机械臂对应关节控制参数 */
#include "../Mechanism/Upper/upper.h"
#include "../Peripheral/CAN/bsp_can.h"

#include <stdbool.h>
#include <stdint.h>

/* 姿态到位判断与动作时序 */
#define ARM_REACH_TOLERANCE_DEG      1.0f
#define ARM_PAIR_PULSE_MS            100U
#define ARM_STAGED_SHOULDER_LEAD_MS  200U
#define ARM_PD13_SHOULDER_LEAD_MS    500U
#define ARM_POSE_REACH_TIMEOUT_MS    1000U /* 预设姿态及过温回收共用的到位超时 */

/* 关节反馈串口帧 */
#define ARM_LINK_MASK         0x03u
#define ARM_LINK_PERIOD_MS    5u
#define ARM_LINK_PAYLOAD_LEN  (1u + 2u * ARM_JOINT_COUNT * 2u)
#define ARM_LINK_FRAME_MAX    32u

typedef enum
{
    PD13_IDLE,
    PD13_WAIT_ELBOW,
    PD13_WAIT_INITIAL,
    PD13_WAIT_POSE_1,
    PD13_WAIT_POSE_2,
    PD13_WAIT_SHOULDER,
    PD13_APPLY_FINAL,
    PD13_WAIT_FINAL
} pd13_stage_t;

typedef enum
{
    SINGLE_IDLE,
    SINGLE_PD13_READY,
    SINGLE_PD13_WAIT
} arm_single_stage_t;

typedef enum
{
    PHOTO_INIT,
    PHOTO_ACTIVE,
    PHOTO_PAUSED
} arm_photo_mode_t;

typedef struct
{
    arm_single_stage_t stage;
    uint32_t start_ms;
    bool pd15_alternate;
} single_pose_state_t;

typedef struct
{
    volatile uint8_t *hold;
    volatile uint8_t *pulse;
    uint32_t deadline;
    bool active;
} arm_output_pair_t;

typedef struct
{
    uint16_t previous_held;
    uint8_t switches;
    bool initialized;
    bool mode_valid;
    bool pc3_low_mode;
} arm_remote_history_t;

typedef struct
{
    pd13_stage_t stage;
    uint32_t deadline;
    const volatile float (*waiting_pose)[ARM_JOINT_COUNT]; /* 空指针表示尚未开始到位计时 */
    uint32_t start_tick;
} arm_pd13_state_t;

typedef struct
{
    const volatile float (*pose)[ARM_JOINT_COUNT];
    uint32_t deadline;
    uint8_t mask;
} arm_staged_pose_t;

typedef struct
{
    arm_photo_mode_t mode;
    uint8_t stable;
    uint8_t count;
} arm_photo_state_t;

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
extern volatile uint8_t arm_debug_target_source[2]; /* 执行器目标位置或末端目标坐标 */
extern volatile uint8_t arm_debug_ik_target_valid[2]; /* 执行器目标位置或末端目标坐标 */

extern volatile uint8_t arm_photo_triggered; /* 机械臂对应关节控制参数 */
extern volatile uint32_t arm_photo_edge_count; /* 机械臂对应关节控制参数 */

extern volatile float arm_pose_pd11[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float arm_pose_pd13[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float arm_pose_pd13_1[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float arm_pose_pd14[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float arm_pose_pd15[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float arm_pose_pd15_1[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float xarm_pose_pd13[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float xarm_pose_pd13_1[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float xarm_pose_pd13_2[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */

extern volatile float xarm_pose_pd13_3[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */
extern volatile float xarm_pose_pd13_4[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态角 */


extern volatile uint8_t arm_joint_zero_calibration[2][5]; /* 按执行器和关节索引存储的零点标定状态 */

/* 单臂和双臂共用相同规则，传入 true 时更新 RS05 目标角，传入 false 时保持原目标角。 */
void Arm_SetSinglePose(uint8_t arm, const volatile float *pose, bool include_rs05);
void Arm_SetDualPose(const volatile float pose[2][ARM_JOINT_COUNT], bool include_rs05);
void Arm_ApplySingleShoulderPose(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT]);
void Arm_ApplySinglePoseExceptShoulder(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT]);
void Arm_SetDualJoint(const volatile float pose[2][ARM_JOINT_COUNT], arm_joint_t joint);
/* 单臂姿态只等待根部到腕部，反馈缺失时仅允许超时结束等待。 */
bool Arm_SinglePoseReached(const volatile float feedback[ARM_JOINT_COUNT],
                           const volatile float pose[ARM_JOINT_COUNT], uint32_t elapsed_ms);

bool Arm_ApplyJointTargetDegrees(uint8_t arm, arm_joint_t joint, float degrees);

bool Arm_AutoEnterIK(uint8_t arm, const float target_cm[3]);
void Arm_AutoExitIK(uint8_t arm);

void Arm_LinkTxService(uint32_t now_ms);
void Arm_TaskInit(void);
void Arm_Task(void *argument);
void Arm_OnFrame(const can_frame_t *frame);
bool Arm_TxQueueInit(void);

#endif
