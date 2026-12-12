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

/* PA8/PA12 鍒囧埌 (0,1) 浜掕ˉ鎬佸悗鍙繚鎸佺殑鏃堕棿 */
#define ARM_PAIR_PULSE_MS 50U

/* 閬ユ帶浣嶅Э鈥滆偐鍏宠妭鍏堣鈥濅袱娈靛紡鎵ц锛坅rm_pose_pd11 褰掗浂銆乤rm_pose_pd14锛夛細
 * 鎸変笅鍚庡厛鍙姩鑲╁叧鑺傦紝淇濇寔 ARM_STAGED_SHOULDER_LEAD_MS 涔嬪悗锛屽啀鎶婂悓涓€鎵瑰叧鑺備竴璧锋墦鍒扮洰鏍囦綅濮裤€?*/
#define ARM_STAGED_SHOULDER_LEAD_MS 400U
#define ARM_PD13_TRANSITION_SEGMENTS 20U
#define ARM_PD13_TRANSITION_SEGMENT_MS 10U

osMutexId_t br_mutex;
volatile float arm_target[2][ARM_JOINT_COUNT];
volatile float br_mit_tau[2][ARM_JOINT_COUNT];
volatile arm_mode_t arm_mode[2][ARM_JOINT_COUNT];
volatile uint8_t arm_remote_select;
volatile uint8_t arm_low_low_mode_enable;
volatile uint8_t arm_enable = 0U;
volatile uint8_t arm_pd13_transition_active;
volatile uint8_t arm_debug_ik_success[2];
volatile uint8_t arm_debug_target_source[2];
volatile uint8_t arm_debug_online[2];
volatile uint8_t arm_debug_ik_target_valid[2];
volatile bool startup_hold_latched[2][ARM_JOINT_COUNT];
static int8_t arm_ik_target_direction[2][3] = {{-1, -1, -1}, {-1, -1, -1}};
static uint8_t dual_pose_sequence;
static uint8_t dual_pose_sequence_stage;
static bool pd13_pd5_delay_started;
static uint32_t pd13_pd5_low_deadline;
static bool xarm_pd13_elbow_pending;
static uint32_t xarm_pd13_elbow_deadline;
static uint32_t arm_pd13_transition_segment;
static uint32_t arm_pd13_transition_last_tick;
static bool xarm_pd13_4_shoulder_pending;
static uint32_t xarm_pd13_4_shoulder_deadline;

/* PA6 楂?+ PA5 浣?妯″紡涓嬬殑鍏夌數妫€娴嬬粨鏋滐細鍙娴嬨€佷笉椹卞姩鍔ㄤ綔銆?*/
volatile uint8_t arm_photo_triggered;
volatile uint32_t arm_photo_edge_count;

/* PA8/PA12 瀵瑰簲鐨勪袱瀵逛簰琛ヨ緭鍑猴細(0,1) 鐘舵€佸彧淇濇寔 ARM_PAIR_PULSE_MS锛岄殢鍚庣珛鍗冲洖鍒?(0,0)銆? * 瓒呮椂鍦?Arm_Task 涓诲惊鐜噷鏃犳潯浠舵墽琛岋紝閬ユ帶鎺夌嚎鏃朵篃涓嶄細鎶婅緭鍑哄崱鍦ㄩ珮鐢靛钩銆?*/
static uint32_t pa8_pulse_deadline;
static uint8_t pa8_pulse_active;
static uint32_t pa12_pulse_deadline;
static uint8_t pa12_pulse_active;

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
                                               const volatile float right_pose[ARM_JOINT_COUNT]);

void Arm_ApplyDualElbowPose(const volatile float left_pose[ARM_JOINT_COUNT],
                                    const volatile float right_pose[ARM_JOINT_COUNT])
{
    if (left_pose == NULL || right_pose == NULL || br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    arm_target[ARM_LARM_INDEX][ARM_JOINT_ELBOW] = left_pose[ARM_JOINT_ELBOW];
    arm_target[ARM_RARM_INDEX][ARM_JOINT_ELBOW] = right_pose[ARM_JOINT_ELBOW];
    osMutexRelease(br_mutex);
}

static void Arm_ApplyDualShoulderPose(const volatile float left_pose[ARM_JOINT_COUNT],
                                      const volatile float right_pose[ARM_JOINT_COUNT])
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

volatile float arm_pose_pd11[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, 
                                                    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
volatile float arm_pose_pd13[2][ARM_JOINT_COUNT] = {{0.0f, 140.0f, 104.0f, -25.0f, 0.0f},
                                                    {0.0f, 140.0f, 104.0f, -25.0f, 0.0f}};
volatile float arm_pose_pd13_1[2][ARM_JOINT_COUNT] = {{0.0f, 144.0f, 104.0f, -23.0f, 0.0f},
                                                      {0.0f, 144.0f, 104.0f, -23.0f, 0.0f}};
volatile float arm_pose_pd13_2[2][ARM_JOINT_COUNT] = {{0.0f, 10.0f, 35.0f, 15.0f, 0.0f},
                                                    {0.0f, 10.0f, 35.0f, 15.0f, 0.0f}};
volatile float arm_pose_pd14[2][ARM_JOINT_COUNT] = {{0.0f, 10.0f, 35.0f, 15.0f, 0.0f},
                                                    {0.0f, 10.0f, 35.0f, 15.0f, 0.0f}};
volatile float arm_pose_pd15[2][ARM_JOINT_COUNT] = {{0.0f, 64.8f, 63.0f, 30.8f, 0.0f},
                                                    {0.0f, 64.8f, 63.0f, 30.8f, 0.0f}};
volatile float arm_pose_pd15_1[2][ARM_JOINT_COUNT] = {{0.0f, 63.4f, 83.6f, 9.56f, 0.0f},
                                                    {0.0f, 63.4f, 83.6f, 9.56f, 0.0f}};
volatile float xarm_pose_pd13[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {0.0f, 55.0f, 47.5f, -53.8f, 0.0f}};
volatile float xarm_pose_pd13_1[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {-88.0f, 55.0f, 47.5f, -55.5f, 0.0f}};
volatile float xarm_pose_pd13_2[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {-88.0f, 57.0f, 40.65f, -46.65f, 0.0f}};
volatile float xarm_pose_pd13_3[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {-88.0f, 55.0f, 47.5f, -53.8f, 0.0f}};
volatile float xarm_pose_pd13_4[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {0.0f, 0.0f, 32.73f, 5.17f, 0.0f}};
volatile float xarm_pose_pd13_5[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {0.0f, 73.75f, 78.52f, 28.20f, 0.0f}};
volatile float xarm_pose_pd15[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
volatile float xarm_pose_pd15_1[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
static void Arm_BeginXarmPd13Transition(void)
{
    arm_pd13_transition_segment = 0U;
    arm_pd13_transition_last_tick = HAL_GetTick();
    arm_pd13_transition_active = 1U;
}

static void Arm_UpdateXarmPd13Transition(void)
{
    /* Keep bypass enabled through the motor service that consumes the final sample. */
    if (arm_pd13_transition_segment == ARM_PD13_TRANSITION_SEGMENTS)
    {
        arm_pd13_transition_active = 0U;
        return;
    }

    uint32_t now = HAL_GetTick();
    if (now - arm_pd13_transition_last_tick < ARM_PD13_TRANSITION_SEGMENT_MS)
        return;

    ++arm_pd13_transition_segment;
    arm_pd13_transition_last_tick = now;
    float progress = (float)arm_pd13_transition_segment / (float)ARM_PD13_TRANSITION_SEGMENTS;
    float right_pose[ARM_JOINT_COUNT];
    for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        float start = xarm_pose_pd13_1[ARM_RARM_INDEX][joint];
        float end = xarm_pose_pd13_2[ARM_RARM_INDEX][joint];
        right_pose[joint] = start + (end - start) * progress;
    }
    /* A4 = 207 + q2 - q3 - q4. */
    right_pose[ARM_JOINT_WRIST] =
        right_pose[ARM_JOINT_SHOULDER] - right_pose[ARM_JOINT_ELBOW] - 63.0f;
    Arm_ApplyDualPose(xarm_pose_pd13_2[ARM_LARM_INDEX], right_pose);
}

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

/* 鍙敼鏌愪竴涓叧鑺傜殑鐩爣瑙掞紝淇濇寔璇ュ叧鑺傚綋鍓嶇殑鎺у埗妯″紡锛? * 鍙宠噦鏍归儴榛樿璧?MIT锛堝甫閲嶅姏鍓嶉锛夛紝杩欓噷涓嶈兘鍍?Upper_SetJointDegrees 閭ｆ牱鍒囨垚 POSITION銆?*/
bool Arm_ApplyJointTargetDegrees(uint8_t arm, arm_joint_t joint, float degrees)
{
    if (arm >= 2U || joint >= ARM_JOINT_COUNT || !isfinite(degrees) || br_mutex == NULL)
        return false;
    osMutexAcquire(br_mutex, osWaitForever);
    arm_target[arm][joint] = Upper_ClampJointTarget(arm, joint, degrees);
    osMutexRelease(br_mutex);
    return true;
}

/* 鑷姩妯″紡杩涘叆 IK锛氫互褰撳墠鏈鍧愭爣浣滀负鐩爣锛屽紑鍚€嗚В骞朵娇鑳?a4 鍨傜洿浜庡湴闈㈡ā寮?*/
void Arm_AutoEnterIK(uint8_t arm)
{
    if (arm >= 2U)
        return;
    Arm_SeedIKTargetFromFeedback(arm);
    Upper_SetArmIKEnabled(arm, true);
    arm_ik_vertical_enabled[arm] = 1U;
    for (uint8_t axis = 0U; axis < 3U; ++axis)
        arm_ik_target_direction[arm][axis] = 1;
}

/* 鑷姩妯″紡閫€鍑?IK锛氬叧閫嗚В骞舵竻鎺夌偣鍔紝閬垮厤娈嬬暀鎸囦护 */
void Arm_AutoExitIK(uint8_t arm)
{
    if (arm >= 2U)
        return;
    Upper_SetArmIKEnabled(arm, false);
    Upper_SetArmIKJog(arm, 0U, 0U);
    arm_ik_vertical_enabled[arm] = 0U;
}

/* 鑷姩妯″紡鏈鐐瑰姩锛歱ositive_axes/negative_axes 浣?0/1/2 = X/Y/Z */
void Arm_AutoSetIKJog(uint8_t arm, uint8_t positive_axes, uint8_t negative_axes)
{
    if (arm >= 2U)
        return;
    Upper_SetArmIKJog(arm, positive_axes, negative_axes);
}

/* 鑷姩妯″紡寮哄埗 a4 鍨傜洿浜庡湴闈紙宸ュ叿杞?pitch 閿?-90掳锛夛紝姣忓懆鏈熻皟鐢ㄥ彲闃叉琚埆鐨勬祦绋嬫竻鎺?*/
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

static uint8_t staged_pose_mask;                 /* bit0=宸﹁噦 bit1=鍙宠噦锛?=娌℃湁寰呮墽琛岀殑浣嶅Э */
static uint32_t staged_pose_deadline;
static const volatile float *staged_pose_row[2]; /* 姣忚噦绗簩娈佃涓嬪彂鐨勪綅濮胯 */

/* 寮€濮嬩袱娈靛紡鎵ц锛歛rm_mask 鎸囧畾鏈鍔ㄤ綔鐨勮噦锛宲ose 鏄浜屾瑕佷笅鍙戠殑浣嶅Э琛紱绗竴娈靛彧涓嬭偐鍏宠妭鐩爣銆?*/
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

/* 鍙栨秷杩樻病鍒版湡鐨勯偅涓€娈碉細鏈熼棿鎸変簡鍒殑閿垨鍒囨崲浜嗛仴鎺фā寮忔椂璋冪敤锛岄伩鍏?400ms 鍚庢妸鏂板姩浣滅洊鎺夈€?*/
static void Arm_CancelStagedPose(void)
{
    staged_pose_mask = 0U;
}

/* 鑲╁叧鑺傚厛鍔ㄦ弧 ARM_STAGED_SHOULDER_LEAD_MS 鍚庯紝鍐嶆妸鍚屼竴鎵瑰叧鑺備竴璧锋墦鍒扮洰鏍囦綅濮裤€?*/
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
            arm_target[arm][joint] = staged_pose_row[arm][joint];
    }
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

void Arm_StartXarmPd13Transition(void)
{
    Arm_ApplyDualElbowPose(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]);
    xarm_pd13_elbow_pending = true;
    xarm_pd13_elbow_deadline = HAL_GetTick() + 200U;
    xarm_pd13_4_shoulder_pending = false;
    pd13_pd5_delay_started = false;
    arm_pd13_transition_active = 0U;
    dual_pose_sequence = 1U;
    dual_pose_sequence_stage = 0U;
}

uint8_t Arm_IsXarmPd13TransitionActive(void)
{
    return (dual_pose_sequence != 0U || arm_pd13_transition_active != 0U) ? 1U : 0U;
}

static void Arm_UpdateDualPoseSequence(void)
{
    if (dual_pose_sequence != 1U || dual_pose_sequence_stage != 3U)
        arm_pd13_transition_active = 0U;
    if (dual_pose_sequence != 1U)
        return;

    if (dual_pose_sequence_stage == 0U && xarm_pd13_elbow_pending &&
        (int32_t)(HAL_GetTick() - xarm_pd13_elbow_deadline) >= 0)
    {
        Arm_ApplyDualPose(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]);
        xarm_pd13_elbow_pending = false;
        dual_pose_sequence_stage = 1U;
    }
    else if (dual_pose_sequence_stage == 1U && Arm_DualPoseReached(xarm_pose_pd13))
    {
        Arm_ApplyDualPose(xarm_pose_pd13_1[ARM_LARM_INDEX], xarm_pose_pd13_1[ARM_RARM_INDEX]);
        dual_pose_sequence_stage = 2U;
    }
    else if (dual_pose_sequence_stage == 2U &&
             Arm_DualPoseReached(xarm_pose_pd13_1))
    {
        Arm_BeginXarmPd13Transition();
        dual_pose_sequence_stage = 3U;
    }
    else if (dual_pose_sequence_stage == 3U && arm_pd13_transition_active != 0U)
    {
        Arm_UpdateXarmPd13Transition();
    }
    else if (dual_pose_sequence_stage == 3U && Arm_DualPoseReached(xarm_pose_pd13_2))
    {
        if (!pd13_pd5_delay_started)
        {
            pd13_pd5_low_deadline = HAL_GetTick() + 500U;
            pd13_pd5_delay_started = true;
        }
        else if ((int32_t)(HAL_GetTick() - pd13_pd5_low_deadline) >= 0)
        {
            pd13_pd5_delay_started = false;
            Arm_ApplyDualPose(xarm_pose_pd13_3[ARM_LARM_INDEX], xarm_pose_pd13_3[ARM_RARM_INDEX]);
            dual_pose_sequence_stage = 4U;
        }
    }
    else if (dual_pose_sequence_stage == 4U && Arm_DualPoseReached(xarm_pose_pd13_3))
    {
        Arm_ApplyDualShoulderPose(xarm_pose_pd13_4[ARM_LARM_INDEX], xarm_pose_pd13_4[ARM_RARM_INDEX]);
        xarm_pd13_4_shoulder_pending = true;
        xarm_pd13_4_shoulder_deadline = HAL_GetTick() + ARM_STAGED_SHOULDER_LEAD_MS;
        dual_pose_sequence_stage = 5U;
    }
    else if (dual_pose_sequence_stage == 5U && xarm_pd13_4_shoulder_pending &&
             (int32_t)(HAL_GetTick() - xarm_pd13_4_shoulder_deadline) >= 0)
    {
        Arm_ApplyDualPose(xarm_pose_pd13_4[ARM_LARM_INDEX], xarm_pose_pd13_4[ARM_RARM_INDEX]);
        xarm_pd13_4_shoulder_pending = false;
        dual_pose_sequence_stage = 6U;
    }
    else if (dual_pose_sequence_stage == 6U && Arm_DualPoseReached(xarm_pose_pd13_4))
    {
        Arm_ApplyDualPose(xarm_pose_pd13_5[ARM_LARM_INDEX], xarm_pose_pd13_5[ARM_RARM_INDEX]);
        dual_pose_sequence_stage = 7U;
    }
    else if (dual_pose_sequence_stage == 7U && Arm_DualPoseReached(xarm_pose_pd13_5))
    {
        dual_pose_sequence = 0U;
        dual_pose_sequence_stage = 0U;
        pd13_pd5_delay_started = false;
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
    static uint8_t guangdian_candidate, guangdian_stable, guangdian_count, guangdian_action;
    static bool guangdian_mode_active, guangdian_interrupted;
    uint16_t current_keys, pressed_keys;
    uint8_t current_pa4;
    bool pa5_low_mode;
    if (status == NULL)
        return;

    if (PC3 != 0U)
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

    /* PA6 楂?+ PA5 浣庯細鍏夌數鍙仛妫€娴嬶紙閲囨牱 + 娑堟姈锛夛紝涓嶉┍鍔ㄤ换浣曚綅濮?搴忓垪锛?     * 璇ユā寮忕殑浣嶅Э鎸夐敭璧颁笅鏂?else if 鍒嗘敮锛圥D13 鍚姩 xarm 浜旀搴忓垪锛夈€?*/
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

    /* PA6 楂?+ PA5 浣庯細搴忓垪鎵ц涓寜 PD13 浠ュ鐨勯敭浼氭墦鏂?xarm 浜旀搴忓垪銆?*/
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
        Arm_SeedIKTargetFromFeedback(Arm_SelectedRemoteArm());
        Arm_EnableRemoteIK();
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
    }
    if (!pa6_low_mode && !pa5_low_mode)
    {
        uint8_t arm = Arm_SelectedRemoteArm();
        /* 杩欎竴娈甸噷鎸変簡 PD11 浠ュ鐨勯敭锛屽氨鍙栨秷杩樻病鍒版湡鐨?PD11 涓ゆ寮忓綊闆躲€?*/
        if ((pressed_keys & (uint16_t)~(1U << 1)) != 0U)
            Arm_CancelStagedPose();
        if ((pressed_keys & (1U << 3)) != 0U)
        {
            if (pd13_wait_gpio_low[arm] != 0U)
            {
                pd13_wait_gpio_low[arm] = 0U;
                pd13_11_by_arm[arm] = 0U;
                if (arm == ARM_LARM_INDEX)
                    gpio_pd5 = 1U;
                Arm_ApplyRemotePose(arm_pose_pd13, false);
                pd15_11_by_arm[arm] = 0U;
            }
            else if (pd13_11_by_arm[arm] == 0U)
            {
                if (arm == ARM_LARM_INDEX)
                    gpio_pd5 = 1U;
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
            /* 鍏堝彧鍔ㄨ偐鍏宠妭 400ms锛屽啀鐢?Arm_ServiceStagedPose 鎶婂叏閮ㄥ叧鑺備竴璧锋墦鍒?arm_pose_pd14銆?*/
            Arm_StartStagedPose((uint8_t)(1U << arm), arm_pose_pd14);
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
            /* 鍏堝彧鍔ㄨ偐鍏宠妭 400ms锛屽啀鐢?Arm_ServiceStagedPose 鎶婂叏閮ㄥ叧鑺備竴璧锋墦鍒?0 浣嶃€?*/
            Arm_StartStagedPose((uint8_t)(1U << arm), arm_pose_pd11);
            if (arm == ARM_LARM_INDEX)
                gpio_pd5 = 0U;
            pd13_11_by_arm[arm] = 0U;
            pd14_11_by_arm[arm] = 0U;
            pd13_wait_gpio_low[arm] = 0U;
            pd15_11_by_arm[arm] = 0U;
        }
    }
    else if (!pa6_low_mode && pa5_low_mode)
    {
        /* PA5 浣庯細鍏夌數鍙仛瑙﹀彂妫€娴嬶紝涓嶅啀鑷姩鎺у埗鏈烘鑷傦紝鍔ㄤ綔鍏ㄩ儴鐢遍仴鎺ф寜閿喅瀹氥€?*/
        if ((pressed_keys & (uint16_t)~(1U << 1)) != 0U)
            Arm_CancelStagedPose();
        if ((pressed_keys & (1U << 3)) != 0U)
        {
            Arm_ApplyDualElbowPose(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]);
            xarm_pd13_elbow_pending = true;
            xarm_pd13_elbow_deadline = HAL_GetTick() + 200U;
            dual_pose_sequence = 1U;
            dual_pose_sequence_stage = 0U;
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
            pd13_10_index = 0U; pd14_10_index = 0U;
            dual_pose_sequence = 0U; dual_pose_sequence_stage = 0U;
        }
        if ((pressed_keys & (1U << 1)) != 0U)
        {
            /* 鍏堝彧鍔ㄨ偐鍏宠妭 400ms锛屽啀鐢?Arm_ServiceStagedPose 鎶婂叏閮ㄥ叧鑺備竴璧锋墦鍒?0 浣嶃€?*/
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
        return; /* 涓婁竴甯ц繕鍦ㄥ彂閫侊紝璺宠繃鏈锛岄伩鍏嶈鐩栫紦鍐?*/
    }
    arm_link_last_ms = now_ms;

    arm_link_frame[index++] = 0xAAu;
    arm_link_frame[index++] = 0x55u;
    arm_link_frame[index++] = 0x01u; /* 鐗堟湰 */
    arm_link_frame[index++] = 0x01u; /* 绫诲瀷锛氬叧鑺傝搴?*/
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
