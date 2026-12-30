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

volatile uint8_t arm_enable = 1U; /* 机械臂总使能状态 */
osMutexId_t br_mutex; /* 机械臂控制数据互斥锁 */
volatile float arm_target[2][ARM_JOINT_COUNT]; /* 按执行器和关节索引存储的目标值 */
volatile float br_mit_tau[2][ARM_JOINT_COUNT]; /* 按执行器和关节索引存储的力矩参数 */
volatile arm_mode_t arm_mode[2][ARM_JOINT_COUNT]; /* 按左右机械臂索引存储的控制状态 */
volatile uint8_t arm_remote_select; /* 遥控器输入状态或当前选择对象 */
volatile uint8_t arm_low_low_mode_enable; /* 功能使能或流程状态标志 */
volatile uint8_t arm_debug_target_source[2]; /* 执行器目标位置或末端目标坐标 */
volatile uint8_t arm_debug_ik_target_valid[2]; /* 执行器目标位置或末端目标坐标 */
volatile bool startup_hold_latched[2][ARM_JOINT_COUNT]; /* 各关节启动保持状态 */
static bool ik_z_positive[2] = {true, true}; /* 松开升降键后切换下一次点动方向 */
static uint8_t pa11_rotation_index; /* 旋转角度档位 */
static arm_remote_history_t previous;

/* 单臂预设姿态和双臂过渡流程 */
static single_pose_state_t single_pose[2];
static arm_pd13_state_t pd13;
static arm_staged_pose_t staged;

/* 光电传感器消抖与气阀输出 */
volatile uint8_t arm_photo_triggered; /* 当前消抖后的触发状态 */
volatile uint32_t arm_photo_edge_count; /* 上升沿累计次数 */
static arm_photo_state_t photo;
static arm_output_pair_t pa8_pair = {&gpio_pd0, &gpio_pd11, 0U, false};
static arm_output_pair_t pa12_pair = {&gpio_pc11, &gpio_pc10, 0U, false};

volatile uint8_t arm_joint_zero_calibration[2][ARM_JOINT_COUNT]; /* 按执行器和关节索引存储的零点标定状态 */
volatile bool arm_zero_calibration_started[2]; /* 关节零点标定状态 */
static bool power_on_zeroing_completed;

static uint16_t arm_link_seq; /* 关节反馈帧序号 */
static uint32_t arm_link_last_ms; /* 上次发送时刻 */
static uint8_t arm_link_frame[ARM_LINK_FRAME_MAX]; /* 串口发送缓冲区 */

volatile float arm_pose_pd11[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 5.0f, 0.0f},
                                                    {0.0f, 0.0f, 0.0f, 5.0f, 0.0f}};
volatile float arm_pose_pd13[2][ARM_JOINT_COUNT] = {{0.0f, 127.29f, 52.40f, 16.90f, 0.0f},
                                                    {0.0f, 139.95f, 105.18f, -19.94f, 0.0f}};
volatile float arm_pose_pd13_1[2][ARM_JOINT_COUNT] = {{0.0f, 134.40f, 57.37f, 14.58f, 0.0f},
                                                      {0.0f, 144.71f, 108.17f, -17.99f, 0.0f}};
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

static void Arm_ToggleOutputPair(arm_output_pair_t *pair)
{
    if (*pair->hold == *pair->pulse)
    {
        *pair->hold = 1U;
        *pair->pulse = 0U;
    }
    else
    {
        *pair->hold ^= 1U;
        *pair->pulse ^= 1U;
    }
    pair->active = *pair->pulse != 0U;
    if (pair->active)
        pair->deadline = HAL_GetTick() + ARM_PAIR_PULSE_MS;
}

static void Arm_ServiceOutputPair(arm_output_pair_t *pair)
{
    if (pair->active && (int32_t)(HAL_GetTick() - pair->deadline) >= 0)
    {
        *pair->hold = 0U;
        *pair->pulse = 0U;
        pair->active = false;
    }
}

void Arm_SetDualJoint(const volatile float pose[2][ARM_JOINT_COUNT], arm_joint_t joint)
{
    if (pose == NULL || (unsigned)joint >= ARM_JOINT_COUNT || br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    arm_target[ARM_LARM_INDEX][joint] = pose[ARM_LARM_INDEX][joint];
    arm_target[ARM_RARM_INDEX][joint] = pose[ARM_RARM_INDEX][joint];
    osMutexRelease(br_mutex);
}

static void Arm_SeedIKTargetFromFeedback(uint8_t arm)
{
    if (arm >= 2U)
        return;
    Upper_SetArmIKTarget(arm, arm_end_position_world[arm][0],
                         arm_end_position_world[arm][1], arm_end_position_world[arm][2]);
}

void Arm_OnFrame(const can_frame_t *frame)
{
    Upper_OnFrame(&upper_state, frame);
    SuctionCup_OnFrame(frame);
    SCB_CleanDCache_by_Addr(arm_feedback_angle, sizeof(arm_feedback_angle));
    SCB_CleanDCache_by_Addr(suction_feedback_angle, sizeof(suction_feedback_angle));
}

static void Arm_SyncEnableModes(bool enabled)
{
    /* 上电初始化时互斥锁可能尚未创建。 */
    if (br_mutex != NULL)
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
    if (br_mutex != NULL)
        osMutexRelease(br_mutex);
}

void Arm_TaskInit(void)
{
    memset(&upper_state, 0, sizeof(upper_state));
    memset((void *)arm_feedback_angle, 0, sizeof(arm_feedback_angle));
    memset((void *)arm_target, 0, sizeof(arm_target));
    memset((void *)br_mit_tau, 0, sizeof(br_mit_tau));
    arm_remote_select = 0U;
    arm_low_low_mode_enable = 0U;
    memset((void *)arm_joint_zero_calibration, 0, sizeof(arm_joint_zero_calibration));
    memset((void *)arm_zero_calibration_started, 0, sizeof(arm_zero_calibration_started));
    memset((void *)startup_hold_latched, 0, sizeof(startup_hold_latched));
    memset((void *)arm_end_target_world, 0, sizeof(arm_end_target_world));
    memset((void *)arm_ik_enable, 0, sizeof(arm_ik_enable));
    memset((void *)arm_ik_vertical_enabled, 0, sizeof(arm_ik_vertical_enabled));
    memset((void *)arm_ik_second_rs00_prefer_small, 0, sizeof(arm_ik_second_rs00_prefer_small));
    ik_z_positive[0] = ik_z_positive[1] = true;
    Arm_SyncEnableModes(arm_enable != 0U);

    M2006_ResetSoftwareZero(&m2006_larm);
}

bool Arm_TxQueueInit(void)
{
    if (br_mutex == NULL)
        br_mutex = osMutexNew(NULL);
    return br_mutex != NULL;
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

bool Arm_AutoEnterIK(uint8_t arm, const float target_cm[3])
{
    if (arm >= 2U || target_cm == NULL ||
        !isfinite(target_cm[0]) || !isfinite(target_cm[1]) || !isfinite(target_cm[2]))
        return false;

    /* 一次提交抓取参数，避免控制任务读到尚未配置完成的目标。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    Upper_ClearArmIKHold(arm);
    arm_ik_vertical_enabled[arm] = 1U;
    Upper_SetArmIKFixedTarget(arm, true);
    Upper_SetArmIKTrajectoryBypass(arm, false);
    ik_z_positive[arm] = false;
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
    Upper_SetArmIKFixedTarget(arm, false);
    Upper_SetArmIKJog(arm, 0U, 0U);
    arm_ik_vertical_enabled[arm] = 0U;
}

void Arm_SetSinglePose(uint8_t arm, const volatile float *pose, bool include_rs05)
{
    if (arm >= 2U || pose == NULL || br_mutex == NULL)
        return;
    arm_debug_target_source[arm] = 1U;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
        if (include_rs05 || joint != ARM_JOINT_ROTATION)
            arm_target[arm][joint] = pose[joint];
    osMutexRelease(br_mutex);
}

void Arm_SetDualPose(const volatile float pose[2][ARM_JOINT_COUNT], bool include_rs05)
{
    if (pose == NULL || br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        if (!include_rs05 && joint == ARM_JOINT_ROTATION)
            continue;
        arm_target[ARM_LARM_INDEX][joint] = pose[ARM_LARM_INDEX][joint];
        arm_target[ARM_RARM_INDEX][joint] = pose[ARM_RARM_INDEX][joint];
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
        arm_target[arm][ARM_JOINT_SHOULDER] =
            Upper_ClampJointTarget(arm, ARM_JOINT_SHOULDER, pose[arm][ARM_JOINT_SHOULDER]);
    }
    osMutexRelease(br_mutex);
    staged.pose = pose;
    staged.mask = arm_mask;
    staged.deadline = HAL_GetTick() + ARM_STAGED_SHOULDER_LEAD_MS;
}

static void Arm_ServiceStagedPose(void)
{
    uint8_t arm_mask;

    if (staged.mask == 0U || (int32_t)(HAL_GetTick() - staged.deadline) < 0)
        return;
    arm_mask = staged.mask;
    staged.mask = 0U;
    if (br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t arm = 0U; arm < 2U; ++arm)
    {
        if ((arm_mask & (uint8_t)(1U << arm)) == 0U)
            continue;
        arm_debug_target_source[arm] = 1U;
        for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
        {
            if (joint == ARM_JOINT_ROTATION)
                continue;
            arm_target[arm][joint] = staged.pose[arm][joint];
        }
    }
    osMutexRelease(br_mutex);
}

static void Arm_StartPowerOnZeroing(void)
{
    if (power_on_zeroing_completed || !m2006_larm.received)
        return;

    M2006_ResetSoftwareZero(&m2006_larm);
    power_on_zeroing_completed = true;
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
        osMutexAcquire(br_mutex, osWaitForever);

    memset((void *)arm_target, 0, sizeof(arm_target));

    if (br_mutex != NULL)
        osMutexRelease(br_mutex);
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
    Arm_AutoExitIK(ARM_LARM_INDEX);
    Arm_AutoExitIK(ARM_RARM_INDEX);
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
    uint32_t now;

    for (uint8_t arm = 0U; arm < 2U; ++arm)
        for (uint8_t joint = ARM_JOINT_ROOT; joint <= ARM_JOINT_WRIST; ++joint)
        {
            const float error = arm_feedback_angle[arm][joint] - pose[arm][joint];
            if (!isfinite(error) || fabsf(error) > ARM_REACH_TOLERANCE_DEG)
            {
                now = HAL_GetTick();
                if (pd13.waiting_pose != pose)
                {
                    pd13.waiting_pose = pose;
                    pd13.start_tick = now;
                }
                if ((uint32_t)(now - pd13.start_tick) >= ARM_POSE_REACH_TIMEOUT_MS)
                {
                    pd13.waiting_pose = NULL;
                    return true;
                }
                return false;
            }
        }

    pd13.waiting_pose = NULL;
    return true;
}

bool Arm_SinglePoseReached(const volatile float feedback[ARM_JOINT_COUNT],
                           const volatile float pose[ARM_JOINT_COUNT], uint32_t elapsed_ms)
{
    if (pose == NULL)
        return false;
    if (elapsed_ms >= ARM_POSE_REACH_TIMEOUT_MS)
        return true;
    if (feedback == NULL)
        return false;
    for (unsigned j = ARM_JOINT_ROOT; j <= ARM_JOINT_WRIST; ++j)
    {
        const float error = feedback[j] - pose[j];
        if (!isfinite(error) || fabsf(error) > ARM_REACH_TOLERANCE_DEG)
            return false;
    }
    return true;
}

static void Arm_UpdateDualPoseSequence(void)
{
    /* 每个控制周期最多推进一步，肩部动作与最终姿态分开下发。 */
    switch (pd13.stage)
    {
    case PD13_WAIT_ELBOW:
        if ((int32_t)(HAL_GetTick() - pd13.deadline) < 0)
            break;
        Arm_SetDualPose(xarm_pose_pd13, false);
        pd13.stage = PD13_WAIT_INITIAL;
        break;
    case PD13_WAIT_INITIAL:
        if (!Arm_DualPoseReached(xarm_pose_pd13))
            break;
        Arm_SetDualPose(xarm_pose_pd13_1, false);
        pd13.stage = PD13_WAIT_POSE_1;
        break;
    case PD13_WAIT_POSE_1:
        if (!Arm_DualPoseReached(xarm_pose_pd13_1))
            break;
        Arm_SetDualPose(xarm_pose_pd13_2, false);
        pd13.stage = PD13_WAIT_POSE_2;
        break;
    case PD13_WAIT_POSE_2:
        if (Arm_DualPoseReached(xarm_pose_pd13_2))
        {
            pd13.deadline = HAL_GetTick() + ARM_PD13_SHOULDER_LEAD_MS;
            pd13.stage = PD13_WAIT_SHOULDER;
        }
        break;
    case PD13_WAIT_SHOULDER:
        if ((int32_t)(HAL_GetTick() - pd13.deadline) < 0)
            break;
        Arm_SetDualJoint(xarm_pose_pd13_3, ARM_JOINT_SHOULDER);
        pd13.stage = PD13_APPLY_FINAL;
        break;
    case PD13_APPLY_FINAL:
        Arm_SetDualPose(xarm_pose_pd13_4, false);
        pd13.stage = PD13_WAIT_FINAL;
        break;
    case PD13_WAIT_FINAL:
        if (Arm_DualPoseReached(xarm_pose_pd13_4))
            pd13.stage = PD13_IDLE;
        break;
    case PD13_IDLE:
        break;
    }
}

static void Arm_EnterRemoteIK(void)
{
    arm_low_low_mode_enable = 0U;
    Arm_SeedIKTargetFromFeedback(ARM_LARM_INDEX);
    Arm_SeedIKTargetFromFeedback(ARM_RARM_INDEX);
    Arm_EnableRemoteIK();
    arm_low_low_mode_enable = 1U;
}

static void Arm_ProcessOutputKeys(uint16_t released_keys, uint8_t arm, bool ik_mode)
{
    if (released_keys & (1U << 6))
        Arm_ToggleOutputPair(&pa8_pair);
    if (released_keys & (1U << 7))
    {
        pa11_rotation_index = (uint8_t)((pa11_rotation_index + 1U) % 3U);
        float angle = 90.0f * pa11_rotation_index;
        if (ik_mode && arm < 2U && arm_ik_vertical_enabled[arm] != 0U)
            angle -= arm_feedback_angle[arm][ARM_JOINT_ROOT];
        arm_target[arm][ARM_JOINT_ROTATION] = angle;
    }
    if (released_keys & (1U << 8))
        Arm_ToggleOutputPair(&pa12_pair);
}

static void Arm_ProcessPhotoSensor(uint16_t released_keys)
{
    const uint8_t sample = (uint8_t)WUSESHI_JIGUANG;
    if (released_keys & (uint16_t)~(1U << 5))
    {
        photo.mode = PHOTO_PAUSED;
        return;
    }
    if ((released_keys & (1U << 5)) || photo.mode == PHOTO_INIT)
    {
        photo.mode = PHOTO_ACTIVE;
        photo.stable = sample;
        photo.count = 0U;
        return;
    }
    if (photo.mode == PHOTO_PAUSED)
        return;
    /* 光电输入只有两种电平，连续三次不同于稳定值即可确认翻转。 */
    if (sample == photo.stable)
    {
        photo.count = 0U;
        return;
    }
    if (++photo.count < 3U)
        return;
    photo.count = 0U;
    photo.stable = sample;
    arm_photo_triggered = sample;
    if (sample != 0U)
        ++arm_photo_edge_count;
}

static void Arm_ProcessSinglePoseKeys(uint16_t released_keys, uint8_t arm, single_pose_state_t *state)
{
    volatile uint8_t *hold = arm == ARM_LARM_INDEX ? &gpio_pd0 : &gpio_pc11;
    if (released_keys & (1U << 3))
    {
        if (state->stage == SINGLE_IDLE)
        {
            *hold = 1U;
            Arm_SetSinglePose(arm, arm_pose_pd13[arm], false);
            state->stage = SINGLE_PD13_READY;
        }
        else if (state->stage == SINGLE_PD13_READY)
        {
            Arm_SetSinglePose(arm, arm_pose_pd13_1[arm], false);
            state->start_ms = HAL_GetTick();
            state->stage = SINGLE_PD13_WAIT;
        }
        state->pd15_alternate = false;
    }
    if (released_keys & (1U << 4))
    {
        Arm_StartStagedPose((uint8_t)(1U << arm), arm_pose_pd14);
        state->stage = SINGLE_IDLE;
        state->pd15_alternate = false;
    }
    if (state->stage == SINGLE_PD13_WAIT &&
        Arm_SinglePoseReached(arm_feedback_angle[arm], arm_pose_pd13_1[arm], HAL_GetTick() - state->start_ms))
    {
        Arm_SetSinglePose(arm, arm_pose_pd14[arm], true);
        state->stage = SINGLE_IDLE;
    }
    if (released_keys & (1U << 5))
    {
        Arm_SetSinglePose(arm, state->pd15_alternate ? arm_pose_pd15_1[arm] : arm_pose_pd15[arm], false);
        state->pd15_alternate = !state->pd15_alternate;
        state->stage = SINGLE_IDLE;
    }
    if (released_keys & (1U << 1))
    {
        Arm_StartStagedPose((uint8_t)(1U << arm), arm_pose_pd11);
        *hold = 0U;
        state->stage = SINGLE_IDLE;
        state->pd15_alternate = false;
    }
}

static void Arm_ProcessRemoteIK(uint16_t held_keys, uint16_t released_keys)
{
    uint8_t arm = arm_remote_select != 0U ? ARM_RARM_INDEX : ARM_LARM_INDEX;
    const uint16_t ik_reenter_keys =
        (uint16_t)((held_keys | released_keys) & (uint16_t)~((1U << 1) | (1U << 2)));
    if (arm_low_low_mode_enable == 0U)
    {
        if (ik_reenter_keys == 0U)
        {
            if ((released_keys & (1U << 2)) != 0U)
            {
                arm_enable ^= 1U;
                Arm_SyncEnableModes(arm_enable != 0U);
                arm_low_low_mode_enable = arm_enable;
                if (arm_enable != 0U)
                {
                    Arm_SeedIKTargetFromFeedback(arm);
                    Arm_EnableRemoteIK();
                }
                else
                {
                    Arm_DisableRemoteIK();
                }
            }
            Upper_SetArmIKJog(0U, 0U, 0U);
            return;
        }
        Arm_EnterRemoteIK();
    }
    if (released_keys & (1U << 0))
    {
        Upper_RequestArmIKHold(arm);
        arm_remote_select ^= 1U;
        arm = arm_remote_select != 0U ? ARM_RARM_INDEX : ARM_LARM_INDEX;
        Upper_ClearArmIKHold(arm);
    }
    if (released_keys & (1U << 1))
    {
        Arm_StartStagedPose((uint8_t)((1U << ARM_LARM_INDEX) | (1U << ARM_RARM_INDEX)), arm_pose_pd11);
        Arm_DisableRemoteIK();
        arm_low_low_mode_enable = 0U;
        gpio_pd5 = 0U;
        pd13.stage = PD13_IDLE;
    }
    if (released_keys & (1U << 4))
    {
        arm_ik_vertical_enabled[arm] ^= 1U;
    }

    if (released_keys & (1U << 2))
    {
        arm_enable ^= 1U;
        Arm_SyncEnableModes(arm_enable != 0U);
        Arm_EnableRemoteIK();
    }

    uint8_t positive_axes = 0U, negative_axes = 0U;
    if ((held_keys & (1U << 12)) != 0U)
        positive_axes |= (uint8_t)(1U << 0);
    if ((held_keys & (1U << 9)) != 0U)
        negative_axes |= (uint8_t)(1U << 0);
    if ((held_keys & (1U << 13)) != 0U)
        positive_axes |= (uint8_t)(1U << 1);
    if ((held_keys & (1U << 11)) != 0U)
        negative_axes |= (uint8_t)(1U << 1);

    if ((released_keys & (1U << 10)) != 0U)
    {
        ik_z_positive[arm] = !ik_z_positive[arm];
    }
    if ((held_keys & (1U << 10)) != 0U)
    {
        if (ik_z_positive[arm])
            positive_axes |= (uint8_t)(1U << 2);
        else
            negative_axes |= (uint8_t)(1U << 2);
    }
    Upper_SetArmIKJog(arm, positive_axes, negative_axes);
    if (released_keys & (1U << 3))
        arm_ik_second_rs00_prefer_small[arm] ^= 1U;
    Arm_ProcessOutputKeys(released_keys, arm, true);
}

static void Arm_ProcessRemote(const send_to_arm_t *status)
{
    if (status == NULL)
        return;

    const bool first_frame = !previous.initialized;
    const bool automatic = pc3_low_mode != 0U;
    const uint8_t switches = status->remote.switch_state;
    const uint8_t changed = switches ^ previous.switches;
    const bool was_ik = previous.mode_valid && (previous.switches & 3U) == 3U;
    if (previous.pc3_low_mode && !automatic)
    {
        Arm_SyncTargetsFromFeedback();
        Arm_DisableRemoteIK();
        arm_low_low_mode_enable = 0U;
    }
    previous.pc3_low_mode = automatic;
    previous.switches = switches;
    previous.initialized = true;

    if (!first_frame && (changed & (1U << 2)))
    {
        /* 置零时取消尚未执行的姿态，防止旧目标在延时结束后重新下发。 */
        pd13 = (arm_pd13_state_t){0};
        staged.mask = 0U;
        for (uint8_t arm = 0U; arm < 2U; ++arm)
            single_pose[arm].stage = SINGLE_IDLE;

        M2006_ResetSoftwareZero(&m2006_larm);
        RS01_ResetSoftwareZero(&rs01_rarm);
        Arm_RequestAllJointMechanicalZeros();
        Arm_ClearArmTargets();
    }
    if (automatic)
    {
        previous.previous_held = 0U;
        previous.mode_valid = false;
        pd13.stage = PD13_IDLE;
        staged.mask = 0U;
        Upper_SetArmIKJog(0U, 0U, 0U);
        return;
    }

    const uint16_t held_keys = Remote_UpperHeld(&status->remote);
    /* 切换控制模式时不把旧模式下的松键传给新模式。 */
    if (changed & 3U)
        previous.previous_held = 0U;
    const uint16_t released_keys = Remote_Released(&previous.previous_held, held_keys, status->remote.online);
    if (first_frame)
        return;

    const bool pa6_low_mode = (switches & (1U << 0)) != 0U;
    const bool pa5_low_mode = (switches & (1U << 1)) != 0U;
    const bool ik_mode = pa6_low_mode && pa5_low_mode;
    if (!pa6_low_mode && pa5_low_mode)
    {
        Arm_ProcessPhotoSensor(released_keys);
        if ((released_keys & (uint16_t)~((1U << 0) | (1U << 2) | (1U << 6) | (1U << 7) | (1U << 8))) != 0U)
            pd13.stage = PD13_IDLE;
    }

    if (previous.mode_valid && (changed & 3U))
    {
        arm_remote_select = 0U;
        pd13.stage = PD13_IDLE;
        pa11_rotation_index = 0U;
        staged.mask = 0U;
    }
    if (was_ik && !ik_mode)
        Arm_DisableRemoteIK();
    if (!was_ik && ik_mode)
        Arm_EnterRemoteIK();
    if (!pa6_low_mode && (!previous.mode_valid || (changed & (1U << 0))))
    {
        for (uint8_t arm = 0U; arm < 2U; ++arm)
            single_pose[arm].stage = SINGLE_IDLE;
    }
    previous.mode_valid = true;
    if (ik_mode)
    {
        Arm_ProcessRemoteIK(held_keys, released_keys);
        return;
    }

    if (!pa6_low_mode && (released_keys & (1U << 0)) != 0U)
    {
        arm_remote_select ^= 1U;
        pa11_rotation_index = 0U;
    }
    if (!pa6_low_mode && (released_keys & (1U << 2)) != 0U)
    {
        arm_enable ^= 1U;
        Arm_SyncEnableModes(arm_enable != 0U);
    }
    if (!pa6_low_mode)
    {
        uint8_t arm = arm_remote_select != 0U ? ARM_RARM_INDEX : ARM_LARM_INDEX;
        if ((released_keys & (uint16_t)~((1U << 0) | (1U << 1))) != 0U)
            staged.mask = 0U;
        if (pa5_low_mode)
        {
            if (released_keys & (1U << 3))
            {
                Arm_SetDualJoint(xarm_pose_pd13, ARM_JOINT_ELBOW);
                /* 每次启动都清除上一次到位等待的目标和计时。 */
                pd13 = (arm_pd13_state_t){
                    .stage = PD13_WAIT_ELBOW,
                    .deadline = HAL_GetTick() + 200U
                };
            }
            if (released_keys & (1U << 1))
            {
                Arm_StartStagedPose((uint8_t)((1U << ARM_LARM_INDEX) | (1U << ARM_RARM_INDEX)), arm_pose_pd11);
                gpio_pd5 = 0U;
                pd13.stage = PD13_IDLE;
            }
        }
        else
            Arm_ProcessSinglePoseKeys(released_keys, arm, &single_pose[arm]);
        Arm_ProcessOutputKeys(released_keys, arm, false);
    }
}

void Arm_Task(void *argument)
{
    uint32_t next = osKernelGetTickCount();
    send_to_arm_t latest_status;
    bool latest_status_valid = false;
    (void)argument;
    for (;;)
    {
        if (osMessageQueueGet(Arm_QueueHandle, &latest_status, NULL, 0U) == osOK)
        {
            latest_status_valid = true;
        }
        if (latest_status_valid)
            Arm_ProcessRemote(&latest_status);
        Arm_ServiceOutputPair(&pa8_pair);
        Arm_ServiceOutputPair(&pa12_pair);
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

