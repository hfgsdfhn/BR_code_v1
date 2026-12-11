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

osMutexId_t br_mutex;
volatile float arm_target[2][ARM_JOINT_COUNT];
volatile float br_mit_tau[2][ARM_JOINT_COUNT];
volatile arm_mode_t arm_mode[2][ARM_JOINT_COUNT];
volatile uint8_t arm_remote_select;
volatile uint8_t arm_low_low_mode_enable;
volatile uint8_t arm_enable = 0U;
volatile uint8_t arm_debug_ik_success[2];
volatile uint8_t arm_debug_target_source[2];
volatile uint8_t arm_debug_online[2];
volatile uint8_t arm_debug_ik_target_valid[2];
volatile bool startup_hold_latched[2][ARM_JOINT_COUNT];
static int8_t arm_ik_target_direction[2][3] = {{-1, -1, -1}, {-1, -1, -1}};
static uint8_t dual_pose_sequence;
static uint8_t dual_pose_sequence_stage;
static bool pd13_pd5_high_seen;
static bool pd13_pd5_delay_started;
static uint32_t pd13_pd5_low_deadline;

static void Arm_ResetSoftwareZeros(void);
static void Arm_StartPowerOnZeroing(void);
static void Arm_RequestAllJointMechanicalZeros(void);
void Arm_ApplyDualPosePreserveRotation(const volatile float left_pose[ARM_JOINT_COUNT],
                                               const volatile float right_pose[ARM_JOINT_COUNT]);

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

volatile float arm_pose_pd11[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.69f, 24.09f, 0.0f}, 
                                                    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
volatile float arm_pose_pd13[2][ARM_JOINT_COUNT] = {{0.0f, 130.0f, 98.57f, 2.43f, 0.0f},
                                                    {0.0f, 130.0f, 98.0f, -20.0f, 0.0f}};
volatile float arm_pose_pd13_1[2][ARM_JOINT_COUNT] = {{0.0f, 155.0f, 110.57f, 14.09f, 0.0f},
                                                      {0.0f, 140.0f, 100.0f, -20.0f, 0.0f}};
volatile float arm_pose_pd13_2[2][ARM_JOINT_COUNT] = {{0.0f, 10.0f, 28.57f, 54.09f, 0.0f},
                                                    {0.0f, 10.0f, 35.0f, 15.0f, 0.0f}};
volatile float arm_pose_pd14[2][ARM_JOINT_COUNT] = {{0.0f, 10.0f, 28.57f, 54.09f, 0.0f},
                                                    {0.0f, 10.0f, 35.0f, 15.0f, 0.0f}};
volatile float arm_pose_pd15[2][ARM_JOINT_COUNT] = {{0.0f, 70.0f, 61.57f, 82.09f, 0.0f},
                                                    {0.0f, 70.0f, 68.0f, 43.0f, 0.0f}};
volatile float arm_pose_pd15_1[2][ARM_JOINT_COUNT] = {{0.0f, 70.0f, 88.57f, 94.09f, 0.0f},
                                                    {0.0f, 70.0f, 95.0f, 55.0f, 0.0f}};
volatile float xarm_pose_pd13[2][ARM_JOINT_COUNT] = {{-85.0f, 30.0f, 38.57f, 19.09f, 0.0f},
                                                    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
volatile float xarm_pose_pd13_1[2][ARM_JOINT_COUNT] = {{-85.0f, 68.0f, 26.57f, 10.09f, 10.0f},
                                                    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
volatile float xarm_pose_pd13_2[2][ARM_JOINT_COUNT] = {{-85.0f, 40.0f, 26.57f, 8.09f, 10.0f},
                                                    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
volatile float xarm_pose_pd13_3[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 28.57f, 24.09f, 0.0f},
                                                    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
volatile float xarm_pose_pd13_4[2][ARM_JOINT_COUNT] = {{0.0f, 70.0f, 98.57f, 34.09f, 0.0f},
                                                    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
volatile float xarm_pose_pd15[2][ARM_JOINT_COUNT] = {{20.0f, 0.0f, 28.57f, 74.09f, 90.0f},
                                                    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
volatile float xarm_pose_pd15_1[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.69f, 24.09f, 0.0f}, 
                                                    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
float br_joint_velocity[2][ARM_JOINT_COUNT];
bool br_grip[2];
volatile uint8_t arm_joint_zero_calibration[2][ARM_JOINT_COUNT];
volatile bool arm_zero_calibration_started[2];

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
                (arm == ARM_LARM_INDEX && joint == ARM_JOINT_ROOT) ? ARM_MODE_POSITION : ARM_MODE_MIT;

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

void Arm_ApplyDualPose(const volatile float left_pose[ARM_JOINT_COUNT],
                              const volatile float right_pose[ARM_JOINT_COUNT])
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

void Arm_ApplyDualPosePreserveRotation(const volatile float left_pose[ARM_JOINT_COUNT],
                                               const volatile float right_pose[ARM_JOINT_COUNT])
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

static void Arm_StartPowerOnZeroing(void)
{
    static bool completed;

    if (completed || !m2006_larm.received || !rs01_rarm.feedback_valid)
        return;

    M2006_ResetSoftwareZero(&m2006_larm);
    RS01_StartMechanicalZeroCalibration(&rs01_rarm);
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
        if (arm == ARM_RARM_INDEX)
            arm_joint_zero_calibration[arm][ARM_JOINT_ROOT] = 1U;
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
static void Arm_DisablePayloadCompensation(void)
{
    gpio_pd5 = 0U;
    Status_SetManualRightOutput(0U);
}

static void Arm_DisableRemoteIK(void)
{
    Upper_SetArmIKJog(0U, 0U, 0U);
    Upper_SetArmIKEnabled(0U, false);
    Upper_SetArmIKEnabled(1U, false);
}
static void Arm_EnableRemoteIK(void)
{
    Upper_SetArmIKEnabled(0U, arm_enable != 0U);
    Upper_SetArmIKEnabled(1U, arm_enable != 0U);
}

static bool Arm_DualPoseReached(const volatile float pose[2][ARM_JOINT_COUNT])
{
    for (uint8_t arm = 0U; arm < 2U; ++arm)
        for (uint8_t joint = ARM_JOINT_ROOT; joint <= ARM_JOINT_WRIST; ++joint)
            if (fabsf(arm_feedback_angle[arm][joint] - pose[arm][joint]) > 5.0f)
                return false;
    return true;
}

static void Arm_UpdateDualPoseSequence(void)
{
    if (dual_pose_sequence == 1U)
    {
        if (dual_pose_sequence_stage == 1U && Arm_DualPoseReached(xarm_pose_pd13))
        {
            Arm_ApplyDualPose(xarm_pose_pd13_1[ARM_LARM_INDEX], xarm_pose_pd13_1[ARM_RARM_INDEX]);
            gpio_pd5 = 1U;
            pd13_pd5_high_seen = true;
            pd13_pd5_delay_started = false;
            dual_pose_sequence_stage = 2U;
        }
        else if (dual_pose_sequence_stage == 2U && pd13_pd5_high_seen)
        {
            if (!pd13_pd5_delay_started && Arm_DualPoseReached(xarm_pose_pd13_1))
            {
                pd13_pd5_low_deadline = HAL_GetTick() + 500U;
                pd13_pd5_delay_started = true;
            }
            else if (pd13_pd5_delay_started &&
                     (int32_t)(HAL_GetTick() - pd13_pd5_low_deadline) >= 0)
            {
                gpio_pd5 = 0U;
                Arm_ApplyDualPose(xarm_pose_pd13_2[ARM_LARM_INDEX],
                                  xarm_pose_pd13_2[ARM_RARM_INDEX]);
                pd13_pd5_high_seen = false;
                pd13_pd5_delay_started = false;
                dual_pose_sequence_stage = 3U;
            }
        }
        else if (dual_pose_sequence_stage == 3U && Arm_DualPoseReached(xarm_pose_pd13_2))
        {
            Arm_ApplyDualPose(xarm_pose_pd13_3[ARM_LARM_INDEX], xarm_pose_pd13_3[ARM_RARM_INDEX]);
            dual_pose_sequence_stage = 4U;
        }
        else if (dual_pose_sequence_stage == 4U && Arm_DualPoseReached(xarm_pose_pd13_3))
        {
            Arm_ApplyDualPose(xarm_pose_pd13_4[ARM_LARM_INDEX], xarm_pose_pd13_4[ARM_RARM_INDEX]);
            dual_pose_sequence_stage = 5U;
        }
        else if (dual_pose_sequence_stage == 5U && Arm_DualPoseReached(xarm_pose_pd13_4))
        {
            dual_pose_sequence = 0U;
            dual_pose_sequence_stage = 0U;
            pd13_pd5_delay_started = false;
        }
    }
}

static void Arm_ProcessRemote(const send_to_arm_t *status)
{
    static uint16_t previous_keys;
    static bool previous_keys_valid;
    static uint8_t pd14_11_index = 1U;
    static uint8_t pd14_10_index;
    static uint8_t pd15_11_index;
    static uint8_t pd13_11_by_arm[2];
    static uint8_t pd13_wait_gpio_low[2];
    static uint8_t pd14_11_by_arm[2] = {1U, 1U};
    static uint8_t pd15_11_by_arm[2];
    static uint8_t pd15_10_index;
    static uint8_t pd13_10_index;
    static uint8_t pa11_rotation_index;
    static uint8_t previous_pa4;
    static bool previous_pa4_valid;
    static bool previous_pose_mode_valid;
    static bool previous_pa6_low_mode;
    static bool previous_pa5_low_mode;
    static bool previous_mode_valid;
    static bool xarm_pd15_rotation_pending;
    static uint32_t xarm_pd15_rotation_deadline;
    static bool pa12_pc10_pulse_active;
    static uint32_t pa12_pc10_pulse_deadline;
    static bool pa8_pd11_pulse_active;
    static uint32_t pa8_pd11_pulse_deadline;
    static uint8_t guangdian_candidate, guangdian_stable, guangdian_count, guangdian_action;
    static bool guangdian_mode_active, guangdian_interrupted;
    uint16_t current_keys, pressed_keys;
    uint8_t current_pa4;
    bool pa5_low_mode;
    if (status == NULL)
        return;

    /* PA12/K8 pulse: PC11 low + PC10 high is held for 100 ms only,
     * then both outputs return low. */
    if (pa12_pc10_pulse_active && (int32_t)(HAL_GetTick() - pa12_pc10_pulse_deadline) >= 0)
    {
        gpio_pc11 = 0U;
        gpio_pc10 = 0U;
        pa12_pc10_pulse_active = false;
    }

    /* PA8/K6 pulse: PD0 low + PD11 high is held for 100 ms only,
     * then both outputs return low. */
    if (pa8_pd11_pulse_active && (int32_t)(HAL_GetTick() - pa8_pd11_pulse_deadline) >= 0)
    {
        gpio_pd0 = 0U;
        gpio_pd11 = 0U;
        pa8_pd11_pulse_active = false;
    }

    /* Reset edge baselines while the remote is offline. */
    if (PC3 != 0U)
    {
        previous_keys_valid = false;
        previous_mode_valid = false;
        previous_pose_mode_valid = false;
        Upper_SetArmIKJog(0U, 0U, 0U);
        return;
    }


    current_pa4 = (uint8_t)((status->remote.switch_state >> 2U) & 1U);
    if (previous_pa4_valid && current_pa4 != previous_pa4)
    {
        Arm_ResetSoftwareZeros();
        Arm_RequestAllJointMechanicalZeros();
        Arm_ClearArmTargets();
    }
    previous_pa4 = current_pa4;
    previous_pa4_valid = true;
    current_keys = (uint16_t)status->remote.key[0] | ((uint16_t)(status->remote.key[1] & 1U) << 8);
    bool pa6_low_mode = ((status->remote.switch_state & (1U << 0U)) != 0U);
    if (!previous_keys_valid)
    {
        previous_keys = current_keys;
        previous_keys_valid = true;
        return;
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
            { guangdian_stable = guangdian_candidate; guangdian_action = 2U; }
            else if (guangdian_count >= 3U && guangdian_stable != guangdian_candidate)
                guangdian_stable = guangdian_candidate;
            else if (guangdian_count >= 3U && guangdian_action == 0U && guangdian_stable == 0U)
                guangdian_action = 1U;
        }
    }
    if (previous_mode_valid && (previous_pa6_low_mode != pa6_low_mode || previous_pa5_low_mode != pa5_low_mode))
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
        xarm_pd15_rotation_pending = false;
        dual_pose_sequence = 0U;
        dual_pose_sequence_stage = 0U;
    }

    if (previous_mode_valid && previous_pa6_low_mode && previous_pa5_low_mode && !(pa6_low_mode && pa5_low_mode))
        Arm_DisableRemoteIK();
    if (pa6_low_mode && pa5_low_mode &&
        (!previous_mode_valid || !previous_pa6_low_mode || !previous_pa5_low_mode))
    {
        arm_low_low_mode_enable = 0U;
        Arm_SeedIKTargetFromFeedback(Arm_SelectedRemoteArm());
        Arm_EnableRemoteIK();
    }
    previous_mode_valid = true;

    if (xarm_pd15_rotation_pending && (int32_t)(HAL_GetTick() - xarm_pd15_rotation_deadline) >= 0)
    {
        Arm_ApplyDualPoseRotation(90.0f, 0.0f);
        xarm_pd15_rotation_pending = false;
    }

    if (!pa6_low_mode && !pa5_low_mode &&
        (!previous_pose_mode_valid || previous_pa6_low_mode != pa6_low_mode || previous_pa5_low_mode != pa5_low_mode))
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
        uint8_t arm = Arm_SelectedRemoteArm();
        if (pressed_keys & (1U << 0))
        {
            arm_remote_select ^= 1U;
            arm = Arm_SelectedRemoteArm();
            Upper_RequestArmIKHold(arm);
        }
        if (pressed_keys & (1U << 1))
        {
            arm_ik_vertical_enabled[arm] ^= 1U;
        }
        /* PD12 controls the total arm enable and synchronizes IK in this mode only.
         */
        if (pressed_keys & (1U << 2))
        {
            arm_enable ^= 1U;
            Arm_EnableRemoteIK();
        }
        uint8_t positive_axes = 0U, negative_axes = 0U;
        for (uint8_t axis = 0U; axis < 3U; ++axis)
        {
            uint16_t mask = (uint16_t)(1U << (3U + axis));
            if (pressed_keys & mask)
            {
                arm_ik_target_direction[arm][axis] = (int8_t)-arm_ik_target_direction[arm][axis];
                if (axis == 0U)
                {
                    pd14_11_index = 0U;
                    pd15_11_index = 0U;
                }
                else if (axis == 1U)
                    pd15_11_index = 0U;
                else
                    pd14_11_index = 0U;
            }
            if (current_keys & mask)
            {
                if (arm_ik_target_direction[arm][axis] > 0)
                    positive_axes |= (uint8_t)(1U << axis);
                else
                    negative_axes |= (uint8_t)(1U << axis);
            }
        }
        Upper_SetArmIKJog(arm, positive_axes, negative_axes);
        if (pressed_keys & (1U << 6))
            arm_ik_second_rs00_prefer_small[arm] ^= 1U;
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
        /* PA12/K8: no action in this mode. The key edge is still decoded into
         * pressed_keys bit 8 so the function can be filled in later. */
        if (pressed_keys & (1U << 8))
        {
        }


        previous_keys = current_keys;
        return;
    }

    if (!pa6_low_mode && pa5_low_mode && dual_pose_sequence == 1U && (pressed_keys & (uint16_t)~((1U << 0) | (1U << 2) | (1U << 6) | (1U << 7) | (1U << 8))) != 0U)
    {
        dual_pose_sequence = 0U;
        dual_pose_sequence_stage = 0U;
    }

    if (!pa6_low_mode && (pressed_keys & (1U << 0)) != 0U)
    {
        arm_remote_select ^= 1U;
        pd14_11_index = 0U;
        pd15_11_index = 0U;
        if (!pa5_low_mode)
            pa11_rotation_index = 0U;
    }
    if (!pa6_low_mode && (pressed_keys & (1U << 2)) != 0U)
    {
        arm_enable ^= 1U;
    }
    if (!pa6_low_mode && !pa5_low_mode)
    {
        uint8_t arm = Arm_SelectedRemoteArm();
        if ((pressed_keys & (1U << 3)) != 0U)
        {
            if (pd13_wait_gpio_low[arm] != 0U)
            {
                pd13_wait_gpio_low[arm] = 0U;
                pd13_11_by_arm[arm] = 0U;
                if (arm == ARM_LARM_INDEX)
                    gpio_pd5 = 1U;
                else
                    Status_SetManualRightOutput(1U);
                Arm_ApplyRemotePose(arm_pose_pd13, false);
                pd15_11_by_arm[arm] = 0U;
            }
            else if (pd13_11_by_arm[arm] == 0U)
            {
                if (arm == ARM_LARM_INDEX)
                    gpio_pd5 = 1U;
                else
                    Status_SetManualRightOutput(1U);
                Arm_ApplyRemotePose(arm_pose_pd13, false);
            }
            else if (pd13_11_by_arm[arm] == 1U)
            {
                Arm_ApplyRemotePose(arm_pose_pd13_1, false);
                pd13_wait_gpio_low[arm] = 1U;
            }
            pd13_11_by_arm[arm] = (pd13_11_by_arm[arm] == 0U) ? 1U : 0U;
            pd15_11_by_arm[arm] = 0U;
        }
        if ((pressed_keys & (1U << 4)) != 0U)
        {
            Arm_ApplyRemotePose(arm_pose_pd14, false);
            pd13_11_by_arm[arm] = 0U;
            pd13_wait_gpio_low[arm] = 0U;
            pd15_11_by_arm[arm] = 0U;
        }
        if (pd13_wait_gpio_low[arm] != 0U)
        {
            bool gpio_low = (arm == ARM_LARM_INDEX) ? (gpio_pd5 == 0U) : (gpio_pc11 != 0U);
            if (gpio_low)
            {
                Arm_ApplyRemotePose(arm_pose_pd13_2, false);
                pd13_wait_gpio_low[arm] = 0U;
                pd13_11_by_arm[arm] = 0U;
            }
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
            Arm_ApplyRemotePose(arm_pose_pd11, false);
            if (arm == ARM_LARM_INDEX)
                gpio_pd5 = 0U;
            else
                Status_SetManualRightOutput(0U);
            pd13_11_by_arm[arm] = 0U;
            pd14_11_by_arm[arm] = 0U;
            pd13_wait_gpio_low[arm] = 0U;
            pd15_11_by_arm[arm] = 0U;
        }
    }
    else if (!pa6_low_mode && pa5_low_mode)
    {
        if (!guangdian_interrupted && (guangdian_action == 1U || guangdian_action == 2U))
        {
            if (guangdian_action == 1U) { Arm_ApplyDualPosePreserveRotation(xarm_pose_pd15[ARM_LARM_INDEX], xarm_pose_pd15[ARM_RARM_INDEX]); xarm_pd15_rotation_deadline = HAL_GetTick() + 200U; xarm_pd15_rotation_pending = true; }
            else { Arm_ApplyDualPose(xarm_pose_pd15_1[ARM_LARM_INDEX], xarm_pose_pd15_1[ARM_RARM_INDEX]); xarm_pd15_rotation_pending = false; }
            guangdian_action = (guangdian_action == 1U) ? 3U : 4U;
        }
        if ((pressed_keys & (1U << 3)) != 0U)
        {
            Arm_ApplyDualPose(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]);
            dual_pose_sequence = 1U;
            dual_pose_sequence_stage = 1U;
            pd13_pd5_high_seen = false;
            pd13_pd5_delay_started = false;
            pd13_10_index = 0U;
            pd14_10_index = 0U;
            pd15_10_index = 0U;
        }
        if ((pressed_keys & (1U << 4)) != 0U)
        {
            /* PD14 remains decoded but has no action in this mode. */
        }
        if ((pressed_keys & (1U << 5)) != 0U && (pressed_keys & (uint16_t)~(1U << 5)) == 0U)
        {
            guangdian_mode_active = true; guangdian_interrupted = false;
            guangdian_candidate = (uint8_t)WUSESHI_JIGUANG;
            guangdian_stable = guangdian_candidate; guangdian_count = 0U; guangdian_action = 0U;
            xarm_pd15_rotation_pending = false;
            pd13_10_index = 0U; pd14_10_index = 0U;
            dual_pose_sequence = 0U; dual_pose_sequence_stage = 0U;
        }
        if ((pressed_keys & (1U << 1)) != 0U)
        {
            Arm_ApplyDualPose(arm_pose_pd11[ARM_LARM_INDEX], arm_pose_pd11[ARM_RARM_INDEX]);
            gpio_pd5 = 0U;
            Status_SetManualRightOutput(0U);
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
                pa8_pd11_pulse_active = false;
            }
            else if (pa5_low_mode)
            {
                gpio_pd0 = 0U; gpio_pd11 = 1U;
                pa8_pd11_pulse_deadline = HAL_GetTick() + 100U;
                pa8_pd11_pulse_active = true;
            }
            else
            {
                gpio_pd0 ^= 1U; gpio_pd11 ^= 1U;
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
                pa12_pc10_pulse_active = false;
            }
            else if (pa5_low_mode)
            {
                gpio_pc11 = 0U; gpio_pc10 = 1U;
                pa12_pc10_pulse_deadline = HAL_GetTick() + 100U;
                pa12_pc10_pulse_active = true;
            }
            else
            {
                gpio_pc11 ^= 1U; gpio_pc10 ^= 1U;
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
        Arm_UpdateDualPoseSequence();
        Upper_Service(HAL_GetTick());
        Arm_StartPowerOnZeroing();
        Arm_LinkTxService(HAL_GetTick());
        next += (osKernelGetTickFreq() * 2U + 999U) / 1000U;
        if (osDelayUntil(next) != osOK)
            next = osKernelGetTickCount();
    }
}

/* ---------------------------------------------------------------------------
 * USART10(PE2/PE3, 921600 8N1) → 无线 DAPLink → 上位机
 * 帧格式与上位机 Protocol.cs 一致，见 机械臂轨迹\MCU发送端示例.c：
 *   AA 55 | 0x01 | 0x01 | seq(u16 LE) | len(u8) | payload | crc16(u16 LE)
 *   payload = mask(1B) + 两臂各 5 × int16 LE（0.01 度），len = 21，整帧 30 字节
 * 传输用中断方式，不阻塞 2 ms 控制周期；上一帧未发完就跳过本次。
 * ------------------------------------------------------------------------- */
static uint16_t arm_link_seq;
static uint32_t arm_link_last_ms;
static uint8_t arm_link_frame[ARM_LINK_FRAME_MAX];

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
        return; /* 上一帧还在发送，跳过本次，避免覆盖缓冲 */
    }
    arm_link_last_ms = now_ms;

    arm_link_frame[index++] = 0xAAu;
    arm_link_frame[index++] = 0x55u;
    arm_link_frame[index++] = 0x01u; /* 版本 */
    arm_link_frame[index++] = 0x01u; /* 类型：关节角度 */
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

