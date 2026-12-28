#include "arm_task.h"
#include "../Communication/guangdian.h"
#include "../Peripheral/CAN/bsp_can.h"
#include "cmsis_os2.h"
#include "cup_task.h"
#include "my_main.h"
#include "status_task.h"
#include "upper.h"
#include "usart.h"
#include <math.h>
#include <string.h>

osMutexId_t br_mutex; /* 与 br_mutex 对应的控制或状态参数 */
volatile float arm_target[2][ARM_JOINT_COUNT]; /* 按执行器和关节索引存储的目标值 */
volatile float br_mit_tau[2][ARM_JOINT_COUNT]; /* 按执行器和关节索引存储的力矩参数 */
volatile arm_mode_t arm_mode[2][ARM_JOINT_COUNT]; /* 按左右机械臂索引存储的控制状态 */
volatile uint8_t arm_remote_select; /* 遥控器输入状态或当前选择对象 */
volatile uint8_t arm_low_low_mode_enable; /* 功能使能或流程状态标志 */
volatile uint8_t arm_enable = 1U; /* 机械臂总使能状态 */
volatile uint8_t arm_debug_ik_success[2]; /* 运行调试诊断状态 */
volatile uint8_t arm_debug_target_source[2]; /* 执行器目标位置或末端目标坐标 */
volatile uint8_t arm_debug_online[2]; /* 运行调试诊断状态 */
volatile uint8_t arm_debug_ik_target_valid[2]; /* 执行器目标位置或末端目标坐标 */
volatile bool startup_hold_latched[2][ARM_JOINT_COUNT]; /* 按索引存储的 startup_hold_latched 数据数组 */
static int8_t arm_ik_target_direction[2][3] = {{-1, -1, -1}, {-1, -1, -1}}; /* 按执行器和关节索引存储的目标值 */
static uint8_t dual_pose_sequence; /* 通信或动作状态序号，用于检测消息新旧和流程推进 */
static uint8_t dual_pose_sequence_stage; /* 通信或动作状态序号，用于检测消息新旧和流程推进 */
static bool xarm_pd13_elbow_pending; /* 功能使能或流程状态标志 */
static uint32_t xarm_pd13_elbow_deadline; /* 动作定时基准或截止时间 */
static bool xarm_pd13_4_shoulder_pending; /* 功能使能或流程状态标志 */
static uint32_t xarm_pd13_4_shoulder_deadline; /* 动作定时基准或截止时间 */
static bool xarm_pd13_hold_before_final; /* 功能使能或流程状态标志 */

volatile uint8_t arm_photo_triggered; /* 机械臂对应关节控制参数 */
volatile uint32_t arm_photo_edge_count; /* 机械臂对应关节控制参数 */

static uint32_t pa8_pulse_deadline; /* 动作定时基准或截止时间 */
static uint8_t pa8_pulse_active; /* 功能使能或流程状态标志 */
static uint32_t pa12_pulse_deadline; /* 动作定时基准或截止时间 */
static uint8_t pa12_pulse_active; /* 功能使能或流程状态标志 */

volatile float arm_pose_pd11[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 5.0f, 0.0f},
                                                    {0.0f, 0.0f, 0.0f, 5.0f, 0.0f}};
volatile float arm_pose_pd13[2][ARM_JOINT_COUNT] = {{0.0f, 127.29f, 52.40f, 16.90f, 0.0f},
                                                    {0.0f, 139.95f, 105.18f, -19.94f, 0.0f}};
volatile float arm_pose_pd13_1[2][ARM_JOINT_COUNT] = {{0.0f, 134.40f, 57.37f, 14.58f, 0.0f},
                                                      {0.0f, 144.71f, 108.17f, -17.99f, 0.0f}};
volatile float arm_pose_pd13_2[2][ARM_JOINT_COUNT] = {{0.0f, 10.0f, 35.0f, 15.0f, 0.0f},
                                                    {0.0f, 10.0f, 35.0f, 15.0f, 0.0f}};
volatile float arm_pose_pd14[2][ARM_JOINT_COUNT] = {{0.0f, 10.0f, 35.0f, 15.0f, 0.0f},
                                                    {0.0f, 10.0f, 35.0f, 15.0f, 0.0f}};
volatile float arm_pose_pd15[2][ARM_JOINT_COUNT] = {{0.0f, 55.16f, 54.98f, 28.90f, 0.0f},
                                                    {0.0f, 38.31f, 44.62f, 20.97f, 0.0f}};
volatile float arm_pose_pd15_1[2][ARM_JOINT_COUNT] = {{0.0f, 63.4f, 83.6f, 9.56f, 0.0f},
                                                    {0.0f, 63.4f, 83.6f, 9.56f, 0.0f}};
volatile float xarm_pose_pd13[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {0.0f, 0.0f, 38.87f, -41.10f, 0.0f}};
volatile float xarm_pose_pd13_1[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {-90.0f, 58.42f, 38.87f, -41.10f, 0.0f}};
volatile float xarm_pose_pd13_2[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {-90.0f, 55.07f, 55.37f, -60.86f, 0.0f}};
volatile float xarm_pose_pd13_3[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {0.0f, 0.0f, 32.73f, 5.17f, 0.0f}};
volatile float xarm_pose_pd13_4[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {0.0f, 70.00f, 110.00f, -35.00f, 0.0f}};
volatile float xarm_pose_pd15[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
volatile float xarm_pose_pd15_1[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
float br_joint_velocity[2][ARM_JOINT_COUNT]; /* 按执行器和关节索引存储的速度值 */
bool br_grip[2]; /* 夹持或吸盘控制状态 */
volatile uint8_t arm_joint_zero_calibration[2][ARM_JOINT_COUNT]; /* 按执行器和关节索引存储的零点标定状态 */
volatile bool arm_zero_calibration_started[2]; /* 关节零点标定状态 */

static uint8_t staged_pose_mask; /* 机械臂预设姿态关节角数组 */
static uint32_t staged_pose_deadline; /* 机械臂预设姿态关节角数组 */
static const volatile float *staged_pose_row[2]; /* 机械臂预设姿态关节角数组 */
static uint16_t arm_link_seq; /* 机械臂对应关节控制参数 */
static uint32_t arm_link_last_ms; /* 机械臂对应关节控制参数 */
static uint8_t arm_link_frame[ARM_LINK_FRAME_MAX]; /* 机械臂对应关节控制参数 */

static void Arm_ServiceOutputPairs(void)
{
    if (pa8_pulse_active != 0U && (int32_t)(HAL_GetTick() - pa8_pulse_deadline) >= 0)
    {
        gpio_pd0 = 0U;
        gpio_pd11 = 0U;
        pa8_pulse_active = 0U;
    }
    if (pa12_pulse_active != 0U && (int32_t)(HAL_GetTick() - pa12_pulse_deadline) >= 0)
    {
        gpio_pc11 = 0U;
        gpio_pc10 = 0U;
        pa12_pulse_active = 0U;
    }
}

static void Arm_ResetSoftwareZeros(void);
static void Arm_StartPowerOnZeroing(void);
static void Arm_RequestAllJointMechanicalZeros(void);
void Arm_ApplyDualPosePreserveRotation(const volatile float left_pose[ARM_JOINT_COUNT],
                                               const volatile float right_pose[ARM_JOINT_COUNT]); /* 按左右机械臂和关节索引存储的预设姿态角 */

void Arm_ApplyDualElbowPose(const volatile float left_pose[ARM_JOINT_COUNT],
                                    const volatile float right_pose[ARM_JOINT_COUNT]) /* 按左右机械臂和关节索引存储的预设姿态角 */
{
    if (left_pose == NULL || right_pose == NULL || br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    arm_target[ARM_LARM_INDEX][ARM_JOINT_ELBOW] = left_pose[ARM_JOINT_ELBOW];
    arm_target[ARM_RARM_INDEX][ARM_JOINT_ELBOW] = right_pose[ARM_JOINT_ELBOW];
    osMutexRelease(br_mutex);
}

static void Arm_ApplyDualShoulderPose(const volatile float left_pose[ARM_JOINT_COUNT],
                                      const volatile float right_pose[ARM_JOINT_COUNT]) /* 按左右机械臂和关节索引存储的预设姿态角 */
{
    if (left_pose == NULL || right_pose == NULL || br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    arm_target[ARM_LARM_INDEX][ARM_JOINT_SHOULDER] = left_pose[ARM_JOINT_SHOULDER];
    arm_target[ARM_RARM_INDEX][ARM_JOINT_SHOULDER] = right_pose[ARM_JOINT_SHOULDER];
    osMutexRelease(br_mutex);
}

static uint8_t Arm_SelectedRemoteArm(void)
{
    return arm_remote_select != 0U ? ARM_RARM_INDEX : ARM_LARM_INDEX;
}

static void Arm_SeedIKTargetFromFeedback(uint8_t arm)
{
    if (arm >= 2U)
        return;
    Upper_SetArmIKTarget(arm, arm_end_position_world[arm][0],
                         arm_end_position_world[arm][1], arm_end_position_world[arm][2]);
}

static float Arm_RotationCommand(uint8_t arm, float base_degrees)
{
    if (arm < 2U && arm_ik_vertical_enabled[arm] != 0U)
        return base_degrees - arm_feedback_angle[arm][ARM_JOINT_ROOT];
    return base_degrees;
}

void Arm_OnFrame(const can_frame_t *frame)
{
    Upper_OnFrame(&upper_state, frame);
    SuctionCup_OnFrame(frame);
    SCB_CleanDCache_by_Addr(arm_feedback_angle, sizeof(arm_feedback_angle));
    SCB_CleanDCache_by_Addr(suction_feedback_angle, sizeof(suction_feedback_angle));
}
void Arm_TaskInit(void)
{
    memset(&upper_state, 0, sizeof(upper_state));
    memset((void *)arm_feedback_angle, 0, sizeof(arm_feedback_angle));
    memset((void *)arm_target, 0, sizeof(arm_target));
    memset((void *)br_mit_tau, 0, sizeof(br_mit_tau));
    memset(br_joint_velocity, 0, sizeof(br_joint_velocity));
    memset(br_grip, 0, sizeof(br_grip));
    arm_remote_select = 0U;
    arm_low_low_mode_enable = 0U;
    memset((void *)arm_joint_zero_calibration, 0, sizeof(arm_joint_zero_calibration));
    memset((void *)arm_zero_calibration_started, 0, sizeof(arm_zero_calibration_started));
    memset((void *)startup_hold_latched, 0, sizeof(startup_hold_latched));
    memset((void *)arm_end_target_world, 0, sizeof(arm_end_target_world));
    memset((void *)arm_ik_enable, 0, sizeof(arm_ik_enable));
    memset((void *)arm_ik_vertical_enabled, 0, sizeof(arm_ik_vertical_enabled));
    memset((void *)arm_ik_second_rs00_prefer_small, 0, sizeof(arm_ik_second_rs00_prefer_small));
    for (unsigned arm = 0U; arm < 2U; ++arm)
        for (unsigned axis = 0U; axis < 3U; ++axis)
            arm_ik_target_direction[arm][axis] = -1;
    memset(&Arm_larm, 0, sizeof(Arm_larm));
    memset(&Arm_rarm, 0, sizeof(Arm_rarm));
    for (unsigned arm = 0; arm < 2U; arm++)
        for (unsigned joint = 0; joint < ARM_JOINT_COUNT; joint++)
            arm_mode[arm][joint] =
                (arm == ARM_LARM_INDEX && joint == ARM_JOINT_ROOT) ? ((arm_enable != 0U) ? ARM_MODE_POSITION : ARM_MODE_DAMPING) : ((arm_enable != 0U) ? ARM_MODE_MIT : ARM_MODE_DAMPING);

    Arm_ResetSoftwareZeros();
}

void Arm_TaskStop(void)
{
    arm_enable = 0U;
}

bool Arm_TxQueueInit(void)
{
    if (br_mutex == NULL)
        br_mutex = osMutexNew(NULL);
    return br_mutex != NULL;
}

static bool arm_set_command(uint8_t arm, arm_joint_t joint, arm_mode_t mode, float target, float tau)
{
    if (arm >= 2U || joint >= ARM_JOINT_COUNT || !isfinite(target) || !isfinite(tau) || br_mutex == NULL)
        return false;
    osMutexAcquire(br_mutex, osWaitForever);
    arm_mode[arm][joint] = mode;
    arm_target[arm][joint] = Upper_ClampJointTarget(arm, joint, target);
    br_mit_tau[arm][joint] = tau;
    osMutexRelease(br_mutex);
    return true;
}

bool Upper_SetJointMIT(uint8_t arm, arm_joint_t joint, float tau_nm, float output_degrees)
{
    return arm_set_command(arm, joint, ARM_MODE_MIT, output_degrees, tau_nm);
}

bool Upper_SetJointModeTarget(uint8_t arm, arm_joint_t joint, arm_mode_t mode, float target_degrees)
{
    return arm_set_command(arm, joint, mode, target_degrees, 0.0f);
}

bool Upper_SetJointDegrees(uint8_t arm, arm_joint_t joint, float degrees)
{
    return arm_set_command(arm, joint, ARM_MODE_POSITION, degrees, 0.0f);
}

bool Arm_ApplyJointTargetDegrees(uint8_t arm, arm_joint_t joint, float degrees)
{
    if (arm >= 2U || joint >= ARM_JOINT_COUNT || !isfinite(degrees) || br_mutex == NULL)
        return false;
    osMutexAcquire(br_mutex, osWaitForever);
    arm_target[arm][joint] = Upper_ClampJointTarget(arm, joint, degrees);
    osMutexRelease(br_mutex);
    return true;
}

bool Arm_AutoEnterIK(uint8_t arm, const float target_cm[3], float rotation_base_deg)
{
    if (arm >= 2U || target_cm == NULL || !isfinite(rotation_base_deg) ||
        !isfinite(target_cm[0]) || !isfinite(target_cm[1]) || !isfinite(target_cm[2]))
        return false;

    /* 一次提交抓取参数，避免控制任务读到尚未配置完成的目标。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    Upper_ClearArmIKHold(arm);
    Arm_AutoSetIKVertical(arm, true);
    Upper_SetArmIKFixedTarget(arm, true);
    Upper_SetArmIKRotationBase(arm, rotation_base_deg);
    Upper_SetArmIKTrajectoryBypass(arm, false);
    for (uint8_t axis = 0U; axis < 3U; ++axis)
        arm_ik_target_direction[arm][axis] = 1;
    Upper_SetArmIKTarget(arm, target_cm[0], target_cm[1], target_cm[2]);
    Upper_SetArmIKEnabled(arm, true);
    __set_PRIMASK(primask);
    return true;
}

void Arm_AutoExitIK(uint8_t arm)
{
    if (arm >= 2U)
        return;
    Upper_SetArmIKEnabled(arm, false);
    Upper_SetArmIKJog(arm, 0U, 0U);
    arm_ik_vertical_enabled[arm] = 0U;
}

void Arm_AutoSetIKJog(uint8_t arm, uint8_t positive_axes, uint8_t negative_axes)
{
    if (arm >= 2U)
        return;
    Upper_SetArmIKJog(arm, positive_axes, negative_axes);
}

void Arm_AutoSetIKVertical(uint8_t arm, bool enable)
{
    if (arm >= 2U)
        return;
    arm_ik_vertical_enabled[arm] = enable ? 1U : 0U;
}

void Upper_QueueArmPositions(bool enable)
{
    arm_enable = enable ? 1U : 0U;
    suction_enable = enable ? 1U : 0U;
    if (!enable)
        Arm_TaskStop();
}

static void Arm_ApplyRemotePose(const volatile float pose[2][ARM_JOINT_COUNT], bool preserve_rotation)
{
    uint8_t arm = arm_remote_select != 0U ? ARM_RARM_INDEX : ARM_LARM_INDEX;
    if (pose == NULL || br_mutex == NULL)
        return;
    arm_debug_target_source[arm] = 1U;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; joint++)
    {
        if (preserve_rotation && joint == ARM_JOINT_ROTATION)
            continue;
        arm_target[arm][joint] = pose[arm][joint];
    }
    osMutexRelease(br_mutex);
}

void Arm_ApplySinglePose(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT])
{
    if (arm >= 2U || pose == NULL || br_mutex == NULL)
        return;
    arm_debug_target_source[arm] = 1U;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
        arm_target[arm][joint] = pose[joint];
    osMutexRelease(br_mutex);
}

void Arm_ApplySinglePosePreserveRotation(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT])
{
    if (arm >= 2U || pose == NULL || br_mutex == NULL)
        return;
    arm_debug_target_source[arm] = 1U;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        if (joint == ARM_JOINT_ROTATION)
            continue;
        arm_target[arm][joint] = pose[joint];
    }
    osMutexRelease(br_mutex);
}

void Arm_ApplyDualPose(const volatile float left_pose[ARM_JOINT_COUNT],
                              const volatile float right_pose[ARM_JOINT_COUNT]) /* 按左右机械臂和关节索引存储的预设姿态角 */
{
    if (left_pose == NULL || right_pose == NULL || br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        arm_target[ARM_LARM_INDEX][joint] = left_pose[joint];
        arm_target[ARM_RARM_INDEX][joint] = right_pose[joint];
    }
    osMutexRelease(br_mutex);
}

void Arm_ApplySingleShoulderPose(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT])
{
    if (arm >= 2U || pose == NULL || br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    arm_mode[arm][ARM_JOINT_SHOULDER] = (arm_enable != 0U) ? ARM_MODE_MIT : ARM_MODE_DAMPING;
    br_mit_tau[arm][ARM_JOINT_SHOULDER] = 0.0f;
    arm_target[arm][ARM_JOINT_SHOULDER] = Upper_ClampJointTarget(arm, ARM_JOINT_SHOULDER, pose[ARM_JOINT_SHOULDER]);
    osMutexRelease(br_mutex);
}

void Arm_ApplySinglePoseExceptShoulder(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT])
{
    if (arm >= 2U || pose == NULL || br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        if (joint != ARM_JOINT_SHOULDER)
        {
            arm_mode[arm][joint] = (arm_enable != 0U) ? ARM_MODE_MIT : ARM_MODE_DAMPING;
            br_mit_tau[arm][joint] = 0.0f;
            arm_target[arm][joint] = Upper_ClampJointTarget(arm, (arm_joint_t)joint, pose[joint]);
        }
    }
    osMutexRelease(br_mutex);
}

void Arm_ApplyDualPosePreserveRotation(const volatile float left_pose[ARM_JOINT_COUNT],
                                               const volatile float right_pose[ARM_JOINT_COUNT]) /* 按左右机械臂和关节索引存储的预设姿态角 */
{
    if (left_pose == NULL || right_pose == NULL || br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        if (joint == ARM_JOINT_ROTATION)
            continue;
        arm_target[ARM_LARM_INDEX][joint] = left_pose[joint];
        arm_target[ARM_RARM_INDEX][joint] = right_pose[joint];
    }
    osMutexRelease(br_mutex);
}

void Arm_ApplyDualPoseRotation(float left_rotation, float right_rotation)
{
    if (br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    arm_target[ARM_LARM_INDEX][ARM_JOINT_ROTATION] = left_rotation;
    arm_target[ARM_RARM_INDEX][ARM_JOINT_ROTATION] = right_rotation;
    osMutexRelease(br_mutex);
}

static void Arm_StartStagedPose(uint8_t arm_mask, const volatile float pose[2][ARM_JOINT_COUNT])
{
    if (arm_mask == 0U || pose == NULL || br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t arm = 0U; arm < 2U; ++arm)
    {
        if ((arm_mask & (uint8_t)(1U << arm)) == 0U)
            continue;
        arm_debug_target_source[arm] = 1U;
        staged_pose_row[arm] = pose[arm];
        arm_target[arm][ARM_JOINT_SHOULDER] =
            Upper_ClampJointTarget(arm, ARM_JOINT_SHOULDER, pose[arm][ARM_JOINT_SHOULDER]);
    }
    osMutexRelease(br_mutex);
    staged_pose_mask = arm_mask;
    staged_pose_deadline = HAL_GetTick() + ARM_STAGED_SHOULDER_LEAD_MS;
}

static void Arm_CancelStagedPose(void)
{
    staged_pose_mask = 0U;
}

static void Arm_ServiceStagedPose(void)
{
    uint8_t arm_mask;

    if (staged_pose_mask == 0U || (int32_t)(HAL_GetTick() - staged_pose_deadline) < 0)
        return;
    arm_mask = staged_pose_mask;
    staged_pose_mask = 0U;
    if (br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t arm = 0U; arm < 2U; ++arm)
    {
        if ((arm_mask & (uint8_t)(1U << arm)) == 0U || staged_pose_row[arm] == NULL)
            continue;
        arm_debug_target_source[arm] = 1U;
        for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
        {
            if (joint == ARM_JOINT_ROTATION)
                continue;
            arm_target[arm][joint] = staged_pose_row[arm][joint];
        }
    }
    osMutexRelease(br_mutex);
}

static void Arm_StartPowerOnZeroing(void)
{
    static bool completed;

    if (completed || !m2006_larm.received)
        return;

    M2006_ResetSoftwareZero(&m2006_larm);
    completed = true;
}

static void Arm_ResetSoftwareZeros(void)
{
    M2006_ResetSoftwareZero(&m2006_larm);
}

static void Arm_RequestAllJointMechanicalZeros(void)
{
    unsigned arm;
    unsigned joint;
    for (arm = 0U; arm < 2U; ++arm)
    {
        arm_zero_calibration_started[arm] = true;
        for (joint = ARM_JOINT_SHOULDER; joint <= ARM_JOINT_ROTATION; ++joint)
            arm_joint_zero_calibration[arm][joint] = 1U;
    }
}

static void Arm_ClearArmTargets(void)
{
    if (br_mutex != NULL)
    {
        osMutexAcquire(br_mutex, osWaitForever);
        memset((void *)arm_target, 0, sizeof(arm_target));
        osMutexRelease(br_mutex);
    }
    else
        memset((void *)arm_target, 0, sizeof(arm_target));
}

static void Arm_SyncTargetsFromFeedback(void)
{
    unsigned arm;
    unsigned joint;

    if (br_mutex != NULL)
        osMutexAcquire(br_mutex, osWaitForever);
    for (arm = 0U; arm < 2U; ++arm)
        for (joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
            arm_target[arm][joint] = arm_feedback_angle[arm][joint];
    if (br_mutex != NULL)
        osMutexRelease(br_mutex);
}

static void Arm_DisableRemoteIK(void)
{
    Upper_SetArmIKJog(0U, 0U, 0U);
    Arm_AutoExitIK(ARM_LARM_INDEX);
    Arm_AutoExitIK(ARM_RARM_INDEX);
}

static void Arm_SyncEnableModes(bool enabled)
{
    if (br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t arm = 0U; arm < 2U; ++arm)
    {
        for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
        {
            if (arm == ARM_LARM_INDEX && joint == ARM_JOINT_ROOT)
                arm_mode[arm][joint] = enabled ? ARM_MODE_POSITION : ARM_MODE_DAMPING;
            else
                arm_mode[arm][joint] = enabled ? ARM_MODE_MIT : ARM_MODE_DAMPING;
            if (!enabled)
                br_mit_tau[arm][joint] = 0.0f;
        }
    }
    osMutexRelease(br_mutex);
}
static void Arm_EnableRemoteIK(void)
{
    Upper_SetArmIKEnabled(0U, arm_enable != 0U);
    Upper_SetArmIKEnabled(1U, arm_enable != 0U);
    if (arm_enable != 0U)
    {
        Upper_SetArmIKTrajectoryBypass(ARM_LARM_INDEX, true);
        Upper_SetArmIKTrajectoryBypass(ARM_RARM_INDEX, true);
    }
}

static bool Arm_DualPoseReached(const volatile float pose[2][ARM_JOINT_COUNT])
{
    static const volatile float (*last_pose)[ARM_JOINT_COUNT];
    static uint32_t start_tick;
    static bool timer_started;
    uint32_t now;

    for (uint8_t arm = 0U; arm < 2U; ++arm)
        for (uint8_t joint = ARM_JOINT_ROOT; joint <= ARM_JOINT_WRIST; ++joint)
            if (fabsf(arm_feedback_angle[arm][joint] - pose[arm][joint]) > ARM_REACH_TOLERANCE_DEG)
            {
                now = HAL_GetTick();
                if (!timer_started || last_pose != pose)
                {
                    last_pose = pose;
                    start_tick = now;
                    timer_started = true;
                }
                if ((uint32_t)(now - start_tick) >= ARM_POSE_REACH_TIMEOUT_MS)
                {
                    timer_started = false;
                    return true;
                }
                return false;
            }

    timer_started = false;
    return true;
}

static bool Arm_SinglePoseReached(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT])
{
    static uint8_t last_arm = 0xFFU;
    static const volatile float *last_pose;
    static uint32_t start_tick;
    static bool timer_started;
    uint32_t now;

    if (arm >= 2U || pose == NULL)
        return false;
    for (uint8_t joint = ARM_JOINT_ROOT; joint <= ARM_JOINT_WRIST; ++joint)
    {
        if (fabsf(arm_feedback_angle[arm][joint] - pose[joint]) > ARM_REACH_TOLERANCE_DEG)
        {
            now = HAL_GetTick();
            if (!timer_started || last_arm != arm || last_pose != pose)
            {
                last_arm = arm;
                last_pose = pose;
                start_tick = now;
                timer_started = true;
            }
            if ((uint32_t)(now - start_tick) >= ARM_POSE_REACH_TIMEOUT_MS)
            {
                timer_started = false;
                return true;
            }
            return false;
        }
    }
    timer_started = false;
    return true;
}

void Arm_StartXarmPd13Transition(void)
{
    Arm_ApplyDualElbowPose(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]);
    xarm_pd13_elbow_pending = true;
    xarm_pd13_elbow_deadline = HAL_GetTick() + 200U;
    xarm_pd13_4_shoulder_pending = false;
    dual_pose_sequence = 1U;
    dual_pose_sequence_stage = 0U;
}

void Arm_StartXarmPd13FinalPose(void)
{
    xarm_pd13_hold_before_final = false;
    dual_pose_sequence = 1U;
    dual_pose_sequence_stage = 6U;
}

void Arm_StartXarmPd13Pose4Only(void)
{
    xarm_pd13_hold_before_final = true;
    Arm_ApplyDualShoulderPose(xarm_pose_pd13_3[ARM_LARM_INDEX], xarm_pose_pd13_3[ARM_RARM_INDEX]);
    xarm_pd13_4_shoulder_pending = true;
    xarm_pd13_4_shoulder_deadline = HAL_GetTick() + ARM_PD13_SHOULDER_LEAD_MS;
    dual_pose_sequence = 1U;
    dual_pose_sequence_stage = 4U;
}

uint8_t Arm_IsXarmPd13TransitionActive(void)
{
    return dual_pose_sequence != 0U ? 1U : 0U;
}

static void Arm_UpdateDualPoseSequence(void)
{
    if (dual_pose_sequence != 1U)
        return;

    if (dual_pose_sequence_stage == 0U && xarm_pd13_elbow_pending &&
        (int32_t)(HAL_GetTick() - xarm_pd13_elbow_deadline) >= 0)
    {
        Arm_ApplyDualPosePreserveRotation(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]);
        xarm_pd13_elbow_pending = false;
        dual_pose_sequence_stage = 1U;
    }
    else if (dual_pose_sequence_stage == 1U && Arm_DualPoseReached(xarm_pose_pd13))
    {
        Arm_ApplyDualPosePreserveRotation(xarm_pose_pd13_1[ARM_LARM_INDEX], xarm_pose_pd13_1[ARM_RARM_INDEX]);
        dual_pose_sequence_stage = 2U;
    }
    else if (dual_pose_sequence_stage == 2U &&
             Arm_DualPoseReached(xarm_pose_pd13_1))
    {
        Arm_ApplyDualPosePreserveRotation(xarm_pose_pd13_2[ARM_LARM_INDEX],
                          xarm_pose_pd13_2[ARM_RARM_INDEX]);
        dual_pose_sequence_stage = 3U;
    }
    else if (dual_pose_sequence_stage == 3U && Arm_DualPoseReached(xarm_pose_pd13_2))
    {
        xarm_pd13_4_shoulder_pending = true;
        xarm_pd13_4_shoulder_deadline = HAL_GetTick() + ARM_PD13_SHOULDER_LEAD_MS;
        dual_pose_sequence_stage = 4U;
    }
    else if (dual_pose_sequence_stage == 4U && xarm_pd13_4_shoulder_pending &&
             (int32_t)(HAL_GetTick() - xarm_pd13_4_shoulder_deadline) >= 0)
    {
        Arm_ApplyDualShoulderPose(xarm_pose_pd13_3[ARM_LARM_INDEX], xarm_pose_pd13_3[ARM_RARM_INDEX]);
        xarm_pd13_4_shoulder_pending = false;
        dual_pose_sequence_stage = 5U;
    }
    else if (dual_pose_sequence_stage == 5U)
    {
        Arm_ApplyDualPosePreserveRotation(xarm_pose_pd13_4[ARM_LARM_INDEX], xarm_pose_pd13_4[ARM_RARM_INDEX]);
        dual_pose_sequence_stage = 6U;
    }
    else if (dual_pose_sequence_stage == 6U && Arm_DualPoseReached(xarm_pose_pd13_4))
    {
        dual_pose_sequence = 0U;
        dual_pose_sequence_stage = 0U;
        xarm_pd13_4_shoulder_pending = false;
    }
}
static void Arm_ProcessRemote(const send_to_arm_t *status)
{
    static uint16_t previous_keys;
    static bool previous_keys_valid;
    static uint8_t pd14_11_index = 1U;
    static uint8_t pd14_10_index;
    static uint8_t pd15_11_index;
    static uint8_t pd13_11_by_arm[2]; /* 按左右机械臂索引存储的控制状态 */
    static uint8_t pd13_wait_gpio_low[2]; /* 按索引存储的 pd13_wait_gpio_low 数据数组 */
    static uint8_t pd14_11_by_arm[2] = {1U, 1U}; /* 按左右机械臂索引存储的控制状态 */
    static uint8_t pd15_11_by_arm[2]; /* 按左右机械臂索引存储的控制状态 */
    static uint8_t pd15_10_index;
    static uint8_t pd13_10_index;
    static uint8_t pa11_rotation_index;
    static uint8_t previous_pa4;
    static bool previous_pa4_valid;
    static bool previous_pose_mode_valid;
    static bool previous_pa6_low_mode;
    static bool previous_pa5_low_mode;
    static bool previous_mode_valid;
    static bool previous_pc3_low_mode;
    static bool previous_pc3_valid;
    static uint8_t guangdian_candidate, guangdian_stable, guangdian_count, guangdian_action;
    static bool guangdian_mode_active, guangdian_interrupted;
    uint16_t current_keys, pressed_keys;
    uint8_t current_pa4;
    bool pa5_low_mode;
    bool entering_manual_mode;
    if (status == NULL)
        return;

    entering_manual_mode = previous_pc3_valid && previous_pc3_low_mode && !pc3_low_mode;
    previous_pc3_low_mode = pc3_low_mode;
    previous_pc3_valid = true;

    if (entering_manual_mode)
    {
        Arm_SyncTargetsFromFeedback();
        Arm_DisableRemoteIK();
        arm_low_low_mode_enable = 0U;
    }

    current_pa4 = (uint8_t)((status->remote.switch_state >> 2U) & 1U);
    if (previous_pa4_valid && current_pa4 != previous_pa4)
    {
        Arm_ResetSoftwareZeros();
        RS01_ResetSoftwareZero(&rs01_rarm);
        Arm_RequestAllJointMechanicalZeros();
        Arm_ClearArmTargets();
    }
    previous_pa4 = current_pa4;
    previous_pa4_valid = true;

    if (pc3_low_mode)
    {
        previous_keys_valid = false;
        previous_mode_valid = false;
        previous_pose_mode_valid = false;
        dual_pose_sequence = 0U;
        dual_pose_sequence_stage = 0U;
        Arm_CancelStagedPose();
        Upper_SetArmIKJog(0U, 0U, 0U);
        return;
    }

    current_keys = (uint16_t)status->remote.key[0] |
                   ((uint16_t)(status->remote.key[1] & 1U) << 8) |
                   ((uint16_t)status->remote.key[2] << 9);
    bool pa6_low_mode = ((status->remote.switch_state & (1U << 0U)) != 0U);
    if (!previous_keys_valid)
    {
        if (entering_manual_mode)
        {
            previous_keys = 0U;
            previous_keys_valid = true;
        }
        else
        {
            previous_keys = current_keys;
            previous_keys_valid = true;
            return;
        }
    }
    pressed_keys = (uint16_t)(current_keys & (uint16_t)~previous_keys);
    pa5_low_mode = ((status->remote.switch_state & (1U << 1U)) != 0U);

    if (!pa6_low_mode && pa5_low_mode)
    {
        uint8_t sample = (uint8_t)WUSESHI_JIGUANG;
        uint16_t other_pressed_keys = (uint16_t)(pressed_keys & (uint16_t)~(1U << 5));
        if (other_pressed_keys != 0U)
        {
            guangdian_mode_active = false;
            guangdian_interrupted = true;
            guangdian_action = 0U;
        }
        else if ((pressed_keys & (1U << 5)) != 0U)
        {
            guangdian_mode_active = true; guangdian_interrupted = false;
            guangdian_candidate = sample; guangdian_stable = sample;
            guangdian_count = 0U; guangdian_action = 0U;
        }
        else if (!guangdian_mode_active && !guangdian_interrupted)
        {
            guangdian_mode_active = true; guangdian_candidate = sample;
            guangdian_stable = sample; guangdian_count = 0U; guangdian_action = 0U;
        }
        if (guangdian_mode_active && !guangdian_interrupted)
        {
            if (sample != guangdian_candidate) { guangdian_candidate = sample; guangdian_count = 1U; }
            else if (guangdian_count < 3U) guangdian_count++;
            if (guangdian_count >= 3U && guangdian_stable == 0U && guangdian_candidate != 0U)
            {
                guangdian_stable = guangdian_candidate;
                guangdian_action = 2U;
                arm_photo_triggered = 1U;
                arm_photo_edge_count++;
            }
            else if (guangdian_count >= 3U && guangdian_stable != guangdian_candidate)
            {
                guangdian_stable = guangdian_candidate;
                if (guangdian_stable == 0U)
                    arm_photo_triggered = 0U;
            }
            else if (guangdian_count >= 3U && guangdian_action == 0U && guangdian_stable == 0U)
                guangdian_action = 1U;
        }
    }

    if (!pa6_low_mode && pa5_low_mode && dual_pose_sequence == 1U &&
        (pressed_keys & (uint16_t)~((1U << 0) | (1U << 2) | (1U << 6) | (1U << 7) | (1U << 8))) != 0U)
    {
        dual_pose_sequence = 0U;
        dual_pose_sequence_stage = 0U;
    }

    if (previous_mode_valid &&
        (previous_pa6_low_mode != pa6_low_mode ||
         previous_pa5_low_mode != pa5_low_mode))
    {
        arm_remote_select = 0U;
        dual_pose_sequence = 0U;
        dual_pose_sequence_stage = 0U;
        pd14_11_index = 0U;
        pd15_11_index = 0U;
        pd13_10_index = 0U;
        pd14_10_index = 0U;
        pd15_10_index = 0U;
        pa11_rotation_index = 0U;
        dual_pose_sequence = 0U;
        dual_pose_sequence_stage = 0U;
        Arm_CancelStagedPose();
    }

    if (previous_mode_valid && previous_pa6_low_mode && previous_pa5_low_mode && !(pa6_low_mode && pa5_low_mode))
        Arm_DisableRemoteIK();
    if (pa6_low_mode && pa5_low_mode &&
        (!previous_mode_valid || !previous_pa6_low_mode || !previous_pa5_low_mode))
    {
        arm_low_low_mode_enable = 0U;
        Arm_SeedIKTargetFromFeedback(ARM_LARM_INDEX);
        Arm_SeedIKTargetFromFeedback(ARM_RARM_INDEX);
        Arm_EnableRemoteIK();
        arm_low_low_mode_enable = 1U;
    }
    previous_mode_valid = true;

    if (!pa6_low_mode &&
        (!previous_pose_mode_valid || previous_pa6_low_mode != pa6_low_mode))
    {
        memset(pd13_11_by_arm, 0, sizeof(pd13_11_by_arm));
        memset(pd13_wait_gpio_low, 0, sizeof(pd13_wait_gpio_low));
        pd14_11_index = 0U;
        pd15_11_index = 0U;
    }
    previous_pa6_low_mode = pa6_low_mode;
    previous_pa5_low_mode = pa5_low_mode;
    previous_pose_mode_valid = true;
    if (pa6_low_mode && pa5_low_mode)
    {
        uint16_t ik_reenter_keys =
            (uint16_t)(pressed_keys & (uint16_t)~((1U << 1) | (1U << 2)));
        if (arm_low_low_mode_enable == 0U)
        {
            if (ik_reenter_keys == 0U)
            {
                if ((pressed_keys & (1U << 2)) != 0U)
                {
                    arm_enable ^= 1U;
                    Arm_SyncEnableModes(arm_enable != 0U);
                    arm_low_low_mode_enable = arm_enable;
                    if (arm_enable != 0U)
                    {
                        Arm_SeedIKTargetFromFeedback(Arm_SelectedRemoteArm());
                        Arm_EnableRemoteIK();
                    }
                    else
                    {
                        Arm_DisableRemoteIK();
                    }
                }
                Upper_SetArmIKJog(0U, 0U, 0U);
                previous_keys = current_keys;
                return;
            }
            arm_low_low_mode_enable = 0U;
            Arm_SeedIKTargetFromFeedback(ARM_LARM_INDEX);
            Arm_SeedIKTargetFromFeedback(ARM_RARM_INDEX);
            Arm_EnableRemoteIK();
            arm_low_low_mode_enable = 1U;
        }
        uint8_t arm = Arm_SelectedRemoteArm();
        if (pressed_keys & (1U << 0))
        {
            const uint8_t previous_arm = arm;
            Upper_RequestArmIKHold(previous_arm);
            arm_remote_select ^= 1U;
            arm = Arm_SelectedRemoteArm();
            Upper_ClearArmIKHold(arm);
        }
        if (pressed_keys & (1U << 1))
        {
            Arm_StartStagedPose((uint8_t)((1U << ARM_LARM_INDEX) | (1U << ARM_RARM_INDEX)), arm_pose_pd11);
            Arm_DisableRemoteIK();
            arm_low_low_mode_enable = 0U;
            gpio_pd5 = 0U;
            pd13_10_index = 0U;
            pd14_10_index = 0U;
            pd15_10_index = 0U;
            dual_pose_sequence = 0U;
            dual_pose_sequence_stage = 0U;
        }
        if (pressed_keys & (1U << 4))
        {
            arm_ik_vertical_enabled[arm] ^= 1U;
        }

        if (pressed_keys & (1U << 2))
        {
            arm_enable ^= 1U;
            Arm_SyncEnableModes(arm_enable != 0U);
            Arm_EnableRemoteIK();
        }


        uint8_t positive_axes = 0U, negative_axes = 0U;
        if ((current_keys & (1U << 12)) != 0U)
            positive_axes |= (uint8_t)(1U << 0);
        if ((current_keys & (1U << 9)) != 0U)
            negative_axes |= (uint8_t)(1U << 0);
        if ((current_keys & (1U << 13)) != 0U)
            positive_axes |= (uint8_t)(1U << 1);
        if ((current_keys & (1U << 11)) != 0U)
            negative_axes |= (uint8_t)(1U << 1);

        if ((pressed_keys & (1U << 10)) != 0U)
        {
            arm_ik_target_direction[arm][2] =
                (int8_t)-arm_ik_target_direction[arm][2];
        }
        if ((current_keys & (1U << 10)) != 0U)
        {
            if (arm_ik_target_direction[arm][2] > 0)
                positive_axes |= (uint8_t)(1U << 2);
            else
                negative_axes |= (uint8_t)(1U << 2);
        }
        Upper_SetArmIKJog(arm, positive_axes, negative_axes);
        if (pressed_keys & (1U << 3))
            arm_ik_second_rs00_prefer_small[arm] ^= 1U;
        if ((pressed_keys & (1U << 6)) != 0U)
        {
            if (gpio_pd0 == gpio_pd11)
            {
                gpio_pd0 = 1U; gpio_pd11 = 0U;
                pa8_pulse_active = 0U;
            }
            else
            {
                gpio_pd0 ^= 1U; gpio_pd11 ^= 1U;
                if (gpio_pd11 != 0U)
                {
                    pa8_pulse_deadline = HAL_GetTick() + ARM_PAIR_PULSE_MS;
                    pa8_pulse_active = 1U;
                }
                else
                {
                    pa8_pulse_active = 0U;
                }
            }
        }
        if (pressed_keys & (1U << 7))
        {
            float rotation_base;
            if (pa11_rotation_index == 0U)
            {
                rotation_base = 90.0f; pa11_rotation_index = 1U;
            }
            else if (pa11_rotation_index == 1U)
            {
                rotation_base = 180.0f; pa11_rotation_index = 2U;
            }
            else
            {
                rotation_base = 0.0f; pa11_rotation_index = 0U;
            }
            Upper_SetArmIKRotationBase(arm, rotation_base);
            arm_target[arm][ARM_JOINT_ROTATION] = Arm_RotationCommand(arm, rotation_base);
        }

        if (pressed_keys & (1U << 8))
        {
            if (gpio_pc11 == gpio_pc10)
            {
                gpio_pc11 = 1U; gpio_pc10 = 0U;
                pa12_pulse_active = 0U;
            }
            else
            {
                gpio_pc11 ^= 1U; gpio_pc10 ^= 1U;
                if (gpio_pc10 != 0U)
                {
                    pa12_pulse_deadline = HAL_GetTick() + ARM_PAIR_PULSE_MS;
                    pa12_pulse_active = 1U;
                }
                else
                {
                    pa12_pulse_active = 0U;
                }
            }
        }

        previous_keys = current_keys;
        return;
    }

    if (!pa6_low_mode && (pressed_keys & (1U << 0)) != 0U)
    {
        arm_remote_select ^= 1U;
        pd14_11_index = 0U;
        pd15_11_index = 0U;
        pa11_rotation_index = 0U;
    }
    if (!pa6_low_mode && (pressed_keys & (1U << 2)) != 0U)
    {
        arm_enable ^= 1U;
        Arm_SyncEnableModes(arm_enable != 0U);
    }
    if (!pa6_low_mode && !pa5_low_mode)
    {
        uint8_t arm = Arm_SelectedRemoteArm();
        if ((pressed_keys & (uint16_t)~((1U << 0) | (1U << 1))) != 0U)
            Arm_CancelStagedPose();
        if ((pressed_keys & (1U << 3)) != 0U)
        {
            if (pd13_11_by_arm[arm] == 0U && pd13_wait_gpio_low[arm] == 0U)
            {
                if (arm == ARM_LARM_INDEX)
                    gpio_pd0 = 1U;
                else
                    gpio_pc11 = 1U;
                Arm_ApplyRemotePose(arm_pose_pd13, true);
                pd13_11_by_arm[arm] = 1U;
            }
            else if (pd13_11_by_arm[arm] == 1U && pd13_wait_gpio_low[arm] == 0U)
            {
                Arm_ApplyRemotePose(arm_pose_pd13_1, true);
                pd13_wait_gpio_low[arm] = 1U;
                pd13_11_by_arm[arm] = 0U;
            }
            pd15_11_by_arm[arm] = 0U;
        }
        if ((pressed_keys & (1U << 4)) != 0U)
        {
            Arm_StartStagedPose((uint8_t)(1U << arm), arm_pose_pd14);
            pd13_11_by_arm[arm] = 0U;
            pd13_wait_gpio_low[arm] = 0U;
            pd15_11_by_arm[arm] = 0U;
        }
        if (pd13_wait_gpio_low[arm] != 0U && Arm_SinglePoseReached(arm, arm_pose_pd13_1[arm]))
        {
            Arm_ApplySinglePosePreserveRotation(arm, arm_pose_pd14[arm]);
            pd13_wait_gpio_low[arm] = 0U;
        }
        if ((pressed_keys & (1U << 5)) != 0U)
        {
            if (pd15_11_by_arm[arm] == 0U)
            {
                Arm_ApplyRemotePose(arm_pose_pd15, true);
            }
            else
            {
                Arm_ApplyRemotePose(arm_pose_pd15_1, true);
            }
            pd15_11_by_arm[arm] = (uint8_t)((pd15_11_by_arm[arm] + 1U) % 2U);
            pd13_11_by_arm[arm] = 0U;
            pd13_wait_gpio_low[arm] = 0U;
            pd14_11_by_arm[arm] = 0U;
        }
        if ((pressed_keys & (1U << 1)) != 0U)
        {
            Arm_StartStagedPose((uint8_t)(1U << arm), arm_pose_pd11);
            if (arm == ARM_LARM_INDEX)
                gpio_pd0 = 0U;
            else
                gpio_pc11 = 0U;
            pd13_11_by_arm[arm] = 0U;
            pd14_11_by_arm[arm] = 0U;
            pd13_wait_gpio_low[arm] = 0U;
            pd15_11_by_arm[arm] = 0U;
        }
    }
    else if (!pa6_low_mode && pa5_low_mode)
    {
        if ((pressed_keys & (uint16_t)~((1U << 0) | (1U << 1))) != 0U)
            Arm_CancelStagedPose();
        if ((pressed_keys & (1U << 3)) != 0U)
        {
            Arm_ApplyDualElbowPose(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]);
            xarm_pd13_elbow_pending = true;
            xarm_pd13_elbow_deadline = HAL_GetTick() + 200U;
            dual_pose_sequence = 1U;
            dual_pose_sequence_stage = 0U;
            pd13_10_index = 0U;
            pd14_10_index = 0U;
            pd15_10_index = 0U;
        }
        if ((pressed_keys & (1U << 4)) != 0U)
        {
        }
        if ((pressed_keys & (1U << 5)) != 0U && (pressed_keys & (uint16_t)~(1U << 5)) == 0U)
        {
            guangdian_mode_active = true; guangdian_interrupted = false;
            guangdian_candidate = (uint8_t)WUSESHI_JIGUANG;
            guangdian_stable = guangdian_candidate; guangdian_count = 0U; guangdian_action = 0U;
            pd13_10_index = 0U; pd14_10_index = 0U;
            dual_pose_sequence = 0U; dual_pose_sequence_stage = 0U;
        }
        if ((pressed_keys & (1U << 1)) != 0U)
        {
            Arm_StartStagedPose((uint8_t)((1U << ARM_LARM_INDEX) | (1U << ARM_RARM_INDEX)), arm_pose_pd11);
            gpio_pd5 = 0U;
            pd13_10_index = 0U;
            pd14_10_index = 0U;
            pd15_10_index = 0U;
            dual_pose_sequence = 0U;
            dual_pose_sequence_stage = 0U;
        }
    }
    if (!pa6_low_mode)
    {
        if ((pressed_keys & (1U << 6)) != 0U)
        {
            if (gpio_pd0 == gpio_pd11)
            {
                gpio_pd0 = 1U; gpio_pd11 = 0U;
                pa8_pulse_active = 0U;
            }
            else
            {
                gpio_pd0 ^= 1U; gpio_pd11 ^= 1U;
                if (gpio_pd11 != 0U)
                {
                    pa8_pulse_deadline = HAL_GetTick() + ARM_PAIR_PULSE_MS;
                    pa8_pulse_active = 1U;
                }
                else
                {
                    pa8_pulse_active = 0U;
                }
            }
        }
        if ((pressed_keys & (1U << 7)) != 0U)
        {
            uint8_t arm = Arm_SelectedRemoteArm();
            if (pa11_rotation_index == 0U) { arm_target[arm][ARM_JOINT_ROTATION] = 90.0f; pa11_rotation_index = 1U; }
            else if (pa11_rotation_index == 1U) { arm_target[arm][ARM_JOINT_ROTATION] = 180.0f; pa11_rotation_index = 2U; }
            else { arm_target[arm][ARM_JOINT_ROTATION] = 0.0f; pa11_rotation_index = 0U; }
        }
        if ((pressed_keys & (1U << 8)) != 0U)
        {
            if (gpio_pc11 == gpio_pc10)
            {
                gpio_pc11 = 1U; gpio_pc10 = 0U;
                pa12_pulse_active = 0U;
            }
            else
            {
                gpio_pc11 ^= 1U; gpio_pc10 ^= 1U;
                if (gpio_pc10 != 0U)
                {
                    pa12_pulse_deadline = HAL_GetTick() + ARM_PAIR_PULSE_MS;
                    pa12_pulse_active = 1U;
                }
                else
                {
                    pa12_pulse_active = 0U;
                }
            }
        }
    }
    previous_keys = current_keys;
}
void Arm_Task(void *argument)
{
    uint32_t next = osKernelGetTickCount();
    send_to_arm_t latest_status;
    bool latest_status_valid = false;
    (void)argument;
    for (;;)
    {
        send_to_arm_t received_status;
        if (osMessageQueueGet(Arm_QueueHandle, &received_status, NULL, 0U) == osOK)
        {
            latest_status = received_status;
            latest_status_valid = true;
        }
        if (latest_status_valid)
            Arm_ProcessRemote(&latest_status);
        Arm_ServiceOutputPairs();
        Arm_UpdateDualPoseSequence();
        Arm_ServiceStagedPose();
        Upper_Service(HAL_GetTick());
        Arm_StartPowerOnZeroing();
        Arm_LinkTxService(HAL_GetTick());
        next += (osKernelGetTickFreq() * 2U + 999U) / 1000U;
        if (osDelayUntil(next) != osOK)
            next = osKernelGetTickCount();
    }
}

static uint16_t Arm_LinkCrc16(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFu;
    uint32_t i, bit;

    for (i = 0u; i < len; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (bit = 0u; bit < 8u; bit++)
        {
            if ((crc & 0x8000u) != 0u)
            {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static int16_t Arm_LinkCentiDeg(float deg)
{
    float value = deg * 100.0f;

    if (value > 32767.0f)
    {
        value = 32767.0f;
    }
    else if (value < -32767.0f)
    {
        value = -32767.0f;
    }
    return (int16_t)lroundf(value);
}

void Arm_LinkTxService(uint32_t now_ms)
{
    uint32_t index = 0u;
    uint32_t arm, joint;
    uint16_t crc;

    if ((uint32_t)(now_ms - arm_link_last_ms) < ARM_LINK_PERIOD_MS)
    {
        return;
    }
    if (huart10.gState != HAL_UART_STATE_READY)
    {
        return;                                                                                                                                                                                                                                                                                                                                 
    }
    arm_link_last_ms = now_ms;

    arm_link_frame[index++] = 0xAAu;
    arm_link_frame[index++] = 0x55u;
    arm_link_frame[index++] = 0x01u;                                     
    arm_link_frame[index++] = 0x01u;                                                                                                                       
    arm_link_frame[index++] = (uint8_t)(arm_link_seq & 0xFFu);
    arm_link_frame[index++] = (uint8_t)((arm_link_seq >> 8) & 0xFFu);
    arm_link_frame[index++] = (uint8_t)ARM_LINK_PAYLOAD_LEN;
    arm_link_frame[index++] = ARM_LINK_MASK;

    for (arm = 0u; arm < 2u; arm++)
    {
        for (joint = 0u; joint < (uint32_t)ARM_JOINT_COUNT; joint++)
        {
            uint16_t raw = (uint16_t)Arm_LinkCentiDeg(arm_feedback_angle[arm][joint]);
            arm_link_frame[index++] = (uint8_t)(raw & 0xFFu);
            arm_link_frame[index++] = (uint8_t)((raw >> 8) & 0xFFu);
        }
    }

    crc = Arm_LinkCrc16(&arm_link_frame[2], 5u + ARM_LINK_PAYLOAD_LEN);
    arm_link_frame[index++] = (uint8_t)(crc & 0xFFu);
    arm_link_frame[index++] = (uint8_t)((crc >> 8) & 0xFFu);

    arm_link_seq++;
    (void)HAL_UART_Transmit_IT(&huart10, arm_link_frame, (uint16_t)index);
}

