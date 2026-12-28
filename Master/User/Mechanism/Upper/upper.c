#include "upper.h"
#include "cup_config.h"
#include "cup_task.h"
#include "arm_task.h"
#include "my_main.h"
#include <math.h>
#include <string.h>

extern volatile float arm_target[2][ARM_JOINT_COUNT]; /* 按执行器和关节索引存储的目标�?*/
extern volatile uint8_t arm_debug_online[2]; /* 按左右机械臂索引存储的控制状�?*/
extern volatile uint8_t arm_debug_ik_target_valid[2]; /* 按执行器和关节索引存储的目标�?*/
extern volatile float arm_pose_pd11[2][ARM_JOINT_COUNT]; /* 按左右机械臂和关节索引存储的预设姿态�??*/
extern volatile float br_mit_tau[2][ARM_JOINT_COUNT]; /* 按执行器和关节索引存储的力矩参数 */
extern float br_joint_velocity[2][ARM_JOINT_COUNT]; /* 按执行器和关节索引存储的速度�?*/
extern bool br_grip[2]; /* 按索引存储�??br_grip 数据数组 */
extern volatile uint8_t arm_joint_zero_calibration[2][ARM_JOINT_COUNT]; /* 按执行器和关节索引存储的零点标定状�??*/
extern volatile bool arm_zero_calibration_started[2]; /* 按执行器和关节索引存储的零点标定状�??*/
extern volatile bool startup_hold_latched[2][ARM_JOINT_COUNT]; /* 按索引存储�??startup_hold_latched 数据数组 */
extern volatile uint8_t arm_enable;
static uint8_t zero_calibration_previous[2][ARM_JOINT_COUNT]; /* 按执行器和关节索引存储的零点标定状�??*/
__ALIGNED(32) volatile float arm_feedback_angle[2][ARM_JOINT_COUNT];
volatile float arm_end_position_world[2][3]; /* 按左右机械臂索引存储的控制状�?*/
volatile float arm_end_target_world[2][3]; /* 按执行器和关节索引存储的目标�?*/
volatile int16_t upper_larm_command_current; /* 机械臂对应关节控制参�?*/
volatile uint32_t upper_larm_command_tick; /* 动作定时基准或截止时??*/
volatile uint8_t arm_ik_enable[2] = {0U, 0U}; /* 按左右机械臂索引存储的控制状�?*/
volatile uint8_t arm_ik_vertical_enabled[2]; /* 功能使能或流程状态标�?*/
volatile float arm_ik_a4_target_deg[2] = {261.0f, 260.0f}; /* 左右机械臂IK姿态A4目标角，单位�?*/
volatile float arm_ik_rotation_base_deg[2]; /* 机械臂对应关节控制参�?*/
volatile uint8_t arm_ik_second_rs00_prefer_small[2]; /* 机械臂对应关节控制参�?*/
static bool arm_ik_applied_prefer_small[2]; /* 机械臂对应关节控制参�?*/
static float arm_ik_tool_pitch_rad[2]; /* 机械臂对应关节控制参�?*/
static bool arm_ik_tool_pitch_valid[2]; /* 功能使能或流程状态标�?*/
static volatile uint16_t arm_ik_jog; /* 机械臂对应关节控制参�?*/
static float arm_ik_last_valid_cm[2][3]; /* 按左右机械臂索引存储的控制状�?*/
static bool arm_ik_has_valid_target[2]; /* 执行器目标位置或末端目标坐标 */
static volatile bool arm_ik_hold_requested[2]; /* 功能使能或流程状态标�?*/
static bool arm_ik_trajectory_bypass[2] = {false, false}; /* IK 控制下是否跳过五次多项式规划 */
static bool arm_ik_fixed_target[2]; /* 是否锁定一次性IK关节目标 */
upper_t upper_state;
Arm_Pos Arm_larm, Arm_rarm;

static float Upper_NormalizeRadians(float angle)
{
    const float pi = 3.14159265358979323846f;
    angle = fmodf(angle + pi, 2.0f * pi);
    if (angle < 0.0f)
        angle += 2.0f * pi;
    return angle - pi;
}

static float upper_feedback_angle_offset[2][ARM_JOINT_COUNT];
static bool upper_feedback_initialized[2][ARM_JOINT_COUNT];

static float Upper_TrackFeedbackRadians(unsigned arm, unsigned joint, float raw)
{
    if (arm >= 2U || joint >= ARM_JOINT_COUNT || !isfinite(raw))
        return 0.0f;
    if (!upper_feedback_initialized[arm][joint])
    {
        const float normalized = Upper_NormalizeRadians(raw);
        upper_feedback_angle_offset[arm][joint] = normalized - raw;
        upper_feedback_initialized[arm][joint] = true;
        return normalized;
    }
    return raw + upper_feedback_angle_offset[arm][joint];
}

static void Upper_ShoulderPositionToRootCm(const float shoulder_m[3], float root_cm[3])
{
    for (unsigned axis = 0U; axis < 3U; ++axis)
        root_cm[axis] = shoulder_m[axis] * 100.0f + br_baselink_offset_cm[axis];
}

volatile uint8_t g_rs_recovery_motion_release = 0U; /* RS 电机恢复运动释放状�?*/

volatile uint8_t larm_manual_tau_enable = 0U; /* 左臂手动关节力矩控制使�??*/
volatile float larm_shoulder_tau_nm = 0.0f; /* ??f 对应的控制或状态参??*/
volatile float larm_elbow_tau_nm = 0.0f; /* ??f 对应的控制或状态参??*/
volatile float larm_wrist_tau_nm = 0.0f; /* ??f 对应的控制或状态参??*/
volatile float larm_rotation_tau_nm = 0.0f; /* ??f 对应的控制或状态参??*/
volatile uint8_t rarm_manual_tau_enable = 0U; /* 右臂手动关节力矩控制使�??*/
volatile float rarm_shoulder_tau_nm = 0.0f; /* ??f 对应的控制或状态参??*/
volatile float rarm_elbow_tau_nm = 0.0f; /* ??f 对应的控制或状态参??*/
volatile float rarm_wrist_tau_nm = 0.0f; /* ??f 对应的控制或状态参??*/
volatile float rarm_rotation_tau_nm = 0.0f; /* ??f 对应的控制或状态参??*/

volatile float br_root_m2006_trajectory_time_s = BR_ROOT_M2006_TRAJECTORY_TIME_S; /* 执行器轨迹规划时�?*/
volatile float br_root_rs01_trajectory_time_s = BR_ROOT_RS01_TRAJECTORY_TIME_S; /* 执行器轨迹规划时�?*/
volatile float br_big_arm_rs00_trajectory_time_s = BR_BIG_ARM_RS00_TRAJECTORY_TIME_S; /* 执行器轨迹规划时�?*/
volatile float br_small_arm_rs00_trajectory_time_s = BR_SMALL_ARM_RS00_TRAJECTORY_TIME_S; /* 执行器轨迹规划时�?*/
volatile float br_j4310_trajectory_time_s = BR_J4310_TRAJECTORY_TIME_S; /* 执行器轨迹规划时�?*/
volatile float br_rs05_trajectory_time_s = BR_RS05_TRAJECTORY_TIME_S; /* 执行器轨迹规划时�?*/

volatile float br_root_rs01_kp = BR_ROOT_RS01_KP; /* 对应执行�?PID 控制增�??*/
volatile float br_root_rs01_kd = BR_ROOT_RS01_KD; /* 对应执行�?PID 控制增�??*/
volatile float br_shoulder_kp = BR_SHOULDER_KP; /* 对应执行�?PID 控制增�??*/
volatile float br_shoulder_kd = BR_SHOULDER_KD; /* 对应执行�?PID 控制增�??*/
volatile float br_elbow_kp = BR_ELBOW_KP; /* 对应执行�?PID 控制增�??*/
volatile float br_elbow_kd = BR_ELBOW_KD; /* 对应执行�?PID 控制增�??*/
volatile float br_wrist_kp = BR_WRIST_KP; /* 对应执行�?PID 控制增�??*/
volatile float br_wrist_kd = BR_WRIST_KD; /* 对应执行�?PID 控制增�??*/
volatile float br_rotation_kp = BR_ROTATION_KP; /* 对应执行�?PID 控制增�??*/
volatile float br_rotation_kd = BR_ROTATION_KD; /* 对应执行�?PID 控制增�??*/
volatile float br_root_m2006_position_kp = BR_ROOT_M2006_POSITION_KP; /* 对应执行�?PID 控制增�??*/
volatile float br_root_m2006_position_ki = BR_ROOT_M2006_POSITION_KI; /* 对应执行�?PID 控制增�??*/
volatile float br_root_m2006_position_kd = BR_ROOT_M2006_POSITION_KD; /* 对应执行�?PID 控制增�??*/
volatile float br_root_m2006_speed_kp = BR_ROOT_M2006_SPEED_KP; /* 执行器速度参数 */
volatile float br_root_m2006_speed_ki = BR_ROOT_M2006_SPEED_KI; /* 执行器速度参数 */
volatile float br_root_m2006_speed_kd = BR_ROOT_M2006_SPEED_KD; /* 执行器速度参数 */
volatile uint8_t arm_motor_gain_enable[2][ARM_GAIN_JOINT_COUNT] =
{
    {1U, 1U, 1U, 1U},
    {1U, 1U, 1U, 1U}
};

volatile float br_el05_ucup_mit_kp = BR_EL05_UCUP_MIT_KP; /* 对应执行�?PID 控制增�??*/
volatile float br_el05_ucup_mit_kd = BR_EL05_UCUP_MIT_KD; /* 对应执行�?PID 控制增�??*/

volatile float br_j4310_ucup_mit_kp = BR_J4310_UCUP_MIT_KP; /* 对应执行�?PID 控制增�??*/
volatile float br_j4310_ucup_mit_kd = BR_J4310_UCUP_MIT_KD; /* 对应执行�?PID 控制增�??*/
volatile float br_j4310_ucup_trajectory_time_s = BR_J4310_UCUP_TRAJECTORY_TIME_S; /* 执行器轨迹规划时�?*/

volatile float br_m2006_cup0_position_kp = BR_M2006_CUP0_POSITION_KP; /* 对应执行�?PID 控制增�??*/
volatile float br_m2006_cup0_position_ki = BR_M2006_CUP0_POSITION_KI; /* 对应执行�?PID 控制增�??*/
volatile float br_m2006_cup0_position_kd = BR_M2006_CUP0_POSITION_KD; /* 对应执行�?PID 控制增�??*/
volatile float br_m2006_cup0_speed_kp = BR_M2006_CUP0_SPEED_KP; /* 执行器速度参数 */
volatile float br_m2006_cup0_speed_ki = BR_M2006_CUP0_SPEED_KI; /* 执行器速度参数 */
volatile float br_m2006_cup0_speed_kd = BR_M2006_CUP0_SPEED_KD; /* 执行器速度参数 */
volatile float br_m2006_cup1_position_kp = BR_M2006_CUP1_POSITION_KP; /* 对应执行�?PID 控制增�??*/
volatile float br_m2006_cup1_position_ki = BR_M2006_CUP1_POSITION_KI; /* 对应执行�?PID 控制增�??*/
volatile float br_m2006_cup1_position_kd = BR_M2006_CUP1_POSITION_KD; /* 对应执行�?PID 控制增�??*/
volatile float br_m2006_cup1_speed_kp = BR_M2006_CUP1_SPEED_KP; /* 执行器速度参数 */
volatile float br_m2006_cup1_speed_ki = BR_M2006_CUP1_SPEED_KI; /* 执行器速度参数 */
volatile float br_m2006_cup1_speed_kd = BR_M2006_CUP1_SPEED_KD; /* 执行器速度参数 */

static uint32_t last_service_tick; /* 动作定时基准或截止时??*/
static volatile bool arm_overtemp_latched[2]; /* 机械臂对应关节控制参�?*/

static void Upper_ApplyTrajectoryTimes(void)
{
    m2006_larm.trajectory_time_s = br_root_m2006_trajectory_time_s;
    rs01_rarm.trajectory_time_s = br_root_rs01_trajectory_time_s;
    rs00_larm[0].trajectory_time_s = br_big_arm_rs00_trajectory_time_s;
    rs00_rarm[0].trajectory_time_s = br_big_arm_rs00_trajectory_time_s;
    rs00_larm[1].trajectory_time_s = br_small_arm_rs00_trajectory_time_s;
    rs00_rarm[1].trajectory_time_s = br_small_arm_rs00_trajectory_time_s;
    j4310_larm.trajectory_time_s = br_j4310_trajectory_time_s;
    j4310_rarm.trajectory_time_s = br_j4310_trajectory_time_s;
    rs05_larm.trajectory_time_s = br_rs05_trajectory_time_s;
    rs05_rarm.trajectory_time_s = br_rs05_trajectory_time_s;
}


void Upper_SetArmIKTarget(uint8_t arm, float x_cm, float y_cm, float z_cm)
{
    if (arm >= 2U || !isfinite(x_cm) || !isfinite(y_cm) || !isfinite(z_cm))
        return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    arm_end_target_world[arm][0] = x_cm;
    arm_end_target_world[arm][1] = y_cm < 0.0f ? 0.0f : y_cm;
    arm_end_target_world[arm][2] = z_cm;
    __set_PRIMASK(primask);
}

void Upper_SetArmIKEnabled(uint8_t arm, bool enable)
{
    if (arm < 2U)
        arm_ik_enable[arm] = enable ? 1U : 0U;
}

void Upper_ClearArmIKHold(uint8_t arm)
{
    if (arm < 2U)
        arm_ik_hold_requested[arm] = false;
}

void Upper_SetArmIKTrajectoryBypass(uint8_t arm, bool bypass)
{
    if (arm < 2U)
        arm_ik_trajectory_bypass[arm] = bypass;
}
void Upper_RequestArmIKHold(uint8_t arm)
{
    if (arm < 2U)
        arm_ik_hold_requested[arm] = true;
}

void Upper_SetArmIKRotationBase(uint8_t arm, float degrees)
{
    if (arm < 2U && isfinite(degrees))
        arm_ik_rotation_base_deg[arm] = degrees;
}

void Upper_SetArmIKFixedTarget(uint8_t arm, bool enable)
{
    if (arm >= 2U)
        return;
    arm_ik_fixed_target[arm] = enable;
    if (!enable)
        arm_ik_hold_requested[arm] = false;
}

void Upper_SetArmPA8ReturnTrajectory(uint8_t arm, bool enable)
{
    float root_m2006_time = BR_ROOT_M2006_TRAJECTORY_TIME_S;
    float root_rs01_time = BR_ROOT_RS01_TRAJECTORY_TIME_S;
    float big_rs00_time = BR_BIG_ARM_RS00_TRAJECTORY_TIME_S;
    float small_rs00_time = BR_SMALL_ARM_RS00_TRAJECTORY_TIME_S;
    float j4310_time = BR_J4310_TRAJECTORY_TIME_S;
    float rs05_time = BR_RS05_TRAJECTORY_TIME_S;

    (void)enable;

    if (arm > ARM_RARM_INDEX)
        return;
    if (arm == ARM_LARM_INDEX)
    {
        m2006_larm.trajectory_time_s = root_m2006_time;
        rs00_larm[0].trajectory_time_s = big_rs00_time;
        rs00_larm[1].trajectory_time_s = small_rs00_time;
        j4310_larm.trajectory_time_s = j4310_time;
        rs05_larm.trajectory_time_s = rs05_time;
    }
    else
    {
        rs01_rarm.trajectory_time_s = root_rs01_time;
        rs00_rarm[0].trajectory_time_s = big_rs00_time;
        rs00_rarm[1].trajectory_time_s = small_rs00_time;
        j4310_rarm.trajectory_time_s = j4310_time;
        rs05_rarm.trajectory_time_s = rs05_time;
    }
}

void Upper_SetArmPD13ReturnTrajectory(uint8_t arm, bool enable)
{
    Upper_SetArmPA8ReturnTrajectory(arm, enable);
}

bool Upper_IsArmIKTargetReachable(uint8_t arm, const volatile float target_cm[3])
{
    float q[BR_ARM_DOF] = {0.0f};
    float target_m[3];
    float target_deg[BR_ARM_DOF] = {0.0f};

    if (arm > ARM_RARM_INDEX || target_cm == NULL)
        return false;
    for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
        q[joint] = arm_feedback_angle[arm][joint] * ARM_DEG_TO_RAD;
    for (uint8_t axis = 0U; axis < 3U; ++axis)
        target_m[axis] = (target_cm[axis] - br_baselink_offset_cm[axis]) * 0.01f;
    return BR_InverseKinematics(&br_gravity_models[arm], target_m, q, target_deg, true,
                                arm_ik_a4_target_deg[arm] * ARM_DEG_TO_RAD,
                                arm_ik_second_rs00_prefer_small[arm] != 0U);
}

void Upper_SetArmIKJog(uint8_t arm, uint8_t positive_axes, uint8_t negative_axes)
{
    if (arm < 2U)
    {
        unsigned axes = (positive_axes & 7U) | ((negative_axes & 7U) << 3U);
        arm_ik_jog = (uint16_t)(axes << (8U * arm));
    }
}

static bool Upper_HoldArmIK(unsigned arm, const float q[BR_ARM_DOF],
                            const float q_deg[BR_ARM_DOF]) /* 按索引存储�??q_deg 数据数组 */
{
    float position_m[3]; /* 按索引存储�??position_m 数据数组 */
    if (!BR_ForwardKinematics(&br_gravity_models[arm], q, position_m))
        return false;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool enabled = arm_ik_enable[arm] != 0U; /* 按左右机械臂索引存储的控制状�?*/
    if (enabled)
    {
        for (unsigned axis = 0U; axis < 3U; ++axis)
        {
            const float position_cm = position_m[axis] * 100.0f + br_baselink_offset_cm[axis]; /* 根部电机坐标下的位�??*/
            arm_end_target_world[arm][axis] = position_cm;
            arm_ik_last_valid_cm[arm][axis] = position_cm;
        }
        for (unsigned joint = ARM_JOINT_ROOT; joint <= ARM_JOINT_WRIST; ++joint)
            arm_target[arm][joint] = q_deg[joint];
        arm_ik_has_valid_target[arm] = true;
        arm_ik_applied_prefer_small[arm] = arm_ik_second_rs00_prefer_small[arm] != 0U;
        arm_ik_hold_requested[arm] = false;
        arm_ik_tool_pitch_valid[arm] = false;
    }
    __set_PRIMASK(primask);
    return enabled;
}

static bool Upper_UpdateArmIK(unsigned arm, const float q[BR_ARM_DOF], float dt)
{
    float requested[3], candidate[3], target_m[3], target_deg[BR_ARM_DOF]; /* target_deg 目标�?*/
    uint32_t primask = __get_PRIMASK();
    if (arm_ik_fixed_target[arm] && arm_ik_has_valid_target[arm])
        return true;
    __disable_irq();
    const unsigned axes = (arm_ik_jog >> (8U * arm)) & 0x3FU;
    const bool vertical = arm_ik_vertical_enabled[arm] != 0U; /* 按左右机械臂索引存储的控制状�?*/
    const bool prefer_small = arm_ik_second_rs00_prefer_small[arm] != 0U; /* 按左右机械臂索引存储的控制状�?*/
    for (unsigned axis = 0U; axis < 3U; ++axis)
        requested[axis] = arm_end_target_world[arm][axis];
    __set_PRIMASK(primask);

    for (unsigned axis = 0U; axis < 3U; ++axis)
    {
        const int direction = (int)((axes >> axis) & 1U) -
                              (int)((axes >> (axis + 3U)) & 1U);
        candidate[axis] = requested[axis] + ARM_IK_JOG_SPEED_CM_S * dt * (float)direction;
        if (axis == 1U)
            candidate[axis] = fmaxf(candidate[axis], fminf(requested[axis], 0.0f));
        target_m[axis] = (candidate[axis] - br_baselink_offset_cm[axis]) * 0.01f;
    }

    float pitch = 0.0f;
    bool pitch_unchanged = !vertical;
    if (!vertical)
        arm_ik_tool_pitch_valid[arm] = false;
    else
    {
        const float target_pitch = arm_ik_a4_target_deg[arm] * ARM_DEG_TO_RAD;
        const float start_pitch = arm_ik_tool_pitch_valid[arm] ? arm_ik_tool_pitch_rad[arm] /* 按左右机械臂索引存储的控制状�?*/
                                : BR_ArmToolPitchRad(&br_gravity_models[arm], q);
        const float delta = remainderf(target_pitch - start_pitch, 360.0f * ARM_DEG_TO_RAD);
        const float step = ARM_IK_PITCH_SPEED_RAD_S * dt;
        pitch = arm_ik_fixed_target[arm] ? target_pitch :
                (fabsf(delta) <= step ? target_pitch
                                      : start_pitch + copysignf(step, delta));
        pitch_unchanged = arm_ik_tool_pitch_valid[arm] && pitch == start_pitch;
    }

    if (pitch_unchanged && arm_ik_has_valid_target[arm] &&
        prefer_small == arm_ik_applied_prefer_small[arm] &&
        memcmp(candidate, arm_ik_last_valid_cm[arm], sizeof(candidate)) == 0 &&
        memcmp(candidate, requested, sizeof(candidate)) == 0)
        return true;

    const bool solved = BR_InverseKinematics(&br_gravity_models[arm], target_m, q,
                                             target_deg, vertical, pitch, prefer_small);
    if (!solved)
    {
        if (arm_ik_has_valid_target[arm])
            memcpy(candidate, arm_ik_last_valid_cm[arm], sizeof(candidate));
        else if (BR_ForwardKinematics(&br_gravity_models[arm], q, target_m))
        {
            for (unsigned axis = 0U; axis < 3U; ++axis)
                candidate[axis] = target_m[axis] * 100.0f + br_baselink_offset_cm[axis];
        }
        else
            return false;
    }

    if (solved && vertical)
        target_deg[ARM_JOINT_ROTATION] = arm_ik_rotation_base_deg[arm] - q[ARM_JOINT_ROOT] * ARM_RAD_TO_DEG;
    if (solved)
    {
        if (target_deg[ARM_JOINT_WRIST] < -90.0f)
            target_deg[ARM_JOINT_WRIST] = -90.0f;
        else if (target_deg[ARM_JOINT_WRIST] > 90.0f)
            target_deg[ARM_JOINT_WRIST] = 90.0f;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    float current[3]; /* ??CAN 通道和电机索引存储的电流数据 */
    for (unsigned axis = 0U; axis < 3U; ++axis)
        current[axis] = arm_end_target_world[arm][axis];
    bool committed = arm_ik_enable[arm] != 0U && !arm_ik_hold_requested[arm] && /* 按左右机械臂索引存储的控制状�?*/
                     (arm_ik_vertical_enabled[arm] != 0U) == vertical &&
                     (arm_ik_second_rs00_prefer_small[arm] != 0U) == prefer_small &&
                     memcmp(current, requested, sizeof(current)) == 0;
    if (committed)
    {
        for (unsigned axis = 0U; axis < 3U; ++axis)
            arm_end_target_world[arm][axis] = candidate[axis];
        if (solved)
        {
            for (unsigned joint = ARM_JOINT_ROOT; joint <= ARM_JOINT_WRIST; ++joint)
                arm_target[arm][joint] = target_deg[joint];
            memcpy(arm_ik_last_valid_cm[arm], candidate, sizeof(candidate));
            arm_ik_has_valid_target[arm] = true;
            arm_ik_applied_prefer_small[arm] = prefer_small;
            if (vertical)
            {
                arm_ik_tool_pitch_rad[arm] = pitch;
                arm_ik_tool_pitch_valid[arm] = true;
            }
            if (arm_ik_fixed_target[arm])
                arm_ik_has_valid_target[arm] = true;
        }
    }
    __set_PRIMASK(primask);
    return committed && solved;
}


bool apply_arm(uint8_t arm, uint8_t joint_index, float target_degrees)
{
    if (joint_index < 1U || joint_index > ARM_JOINT_COUNT)
    {
        return false;
    }
    return Upper_SetJointDegrees(arm,
                                 (arm_joint_t)(joint_index - 1U),
                                 target_degrees);
}

bool apply_cup(uint8_t cup, uint8_t index, float target_degrees)
{
    if (cup >= 2U || index >= 3U)
    {
        return false;
    }
    if (index < 2U)
    {
        const m2006_t *motor = (cup == ucup) ? &m2006_ucup[index] : &m2006_dcup[index];
        target_degrees = M2006_ClampPositionDegrees(motor, target_degrees);
    }
    suction_target[cup][index] = target_degrees;
    return true;
}


static void Upper_ZeroCalibrationRequest(unsigned arm, unsigned joint)
{
    uint8_t active = arm_joint_zero_calibration[arm][joint] != 0U; /* 按执行器和关节索引存储的零点标定状�??*/

    if (active)
    {
        if (joint == ARM_JOINT_ROOT && arm == ARM_RARM_INDEX)
        {
            if (!zero_calibration_previous[arm][joint])
            {
                RS01_Stop(&rs01_rarm);
                PID_Reset(&rs01_rarm.cascade_position_pid);
                PID_Reset(&rs01_rarm.cascade_speed_pid);
                RS01_StartSoftwareZeroCalibration(&rs01_rarm);
            }
        }
        else if (joint == ARM_JOINT_SHOULDER || joint == ARM_JOINT_ELBOW)
        {
            rs00_t *motor = (arm == ARM_LARM_INDEX ? rs00_larm : rs00_rarm) + (joint == ARM_JOINT_SHOULDER ? 0 : 1);
            if (!zero_calibration_previous[arm][joint])
            {
                (void)RS00_Stop(motor);
                PID_Reset(&motor->cascade_position_pid);
                PID_Reset(&motor->cascade_speed_pid);
            }
            motor->set_zero_position_request = 1U;
        }
        else if (joint == ARM_JOINT_WRIST)
        {
            j4310_t *motor = arm == ARM_LARM_INDEX ? &j4310_larm : &j4310_rarm;
            motor->set_zero_position_request = 1U;
        }
        else if (joint == ARM_JOINT_ROTATION)
        {
            rs05_t *m = arm == ARM_LARM_INDEX ? &rs05_larm : &rs05_rarm;
            if (!zero_calibration_previous[arm][joint])
            {
                RS05_Stop(m);
                PID_Reset(&m->cascade_position_pid);
                PID_Reset(&m->cascade_speed_pid);
                RS05_StartMechanicalZeroCalibration(m);
            }
        }
    }
    zero_calibration_previous[arm][joint] = active;
}

static void Upper_ZeroCalibrationComplete(unsigned arm, unsigned joint)
{
    bool at_zero = false;
    bool pending = false;
    if (joint == ARM_JOINT_ROOT)
    {
        if (arm == ARM_RARM_INDEX){pending = RS01_IsSoftwareZeroCalibrationPending(&rs01_rarm); at_zero = rs01_rarm.feedback_valid && fabsf(rs01_rarm.position) <= RS01_ZERO_POSITION_TOLERANCE_RAD;}
    }
    else if (joint == ARM_JOINT_SHOULDER || joint == ARM_JOINT_ELBOW)
    {
        rs00_t *m = (arm == ARM_LARM_INDEX ? rs00_larm : rs00_rarm) + (joint == ARM_JOINT_SHOULDER ? 0 : 1);
        pending = m->set_zero_position_request != 0U; at_zero = m->feedback_valid && fabsf(m->single_position) <= RS00_ZERO_POSITION_TOLERANCE_RAD;
    }
    else if (joint == ARM_JOINT_WRIST)
    {
        j4310_t *m = arm == ARM_LARM_INDEX ? &j4310_larm : &j4310_rarm;
        pending = m->set_zero_position_request != 0U; at_zero = m->feedback.received && fabsf(m->feedback.position_rad) <= J4310_ZERO_POSITION_TOLERANCE_RAD;
    }
    else if (joint == ARM_JOINT_ROTATION)
    {
        rs05_t *m = arm == ARM_LARM_INDEX ? &rs05_larm : &rs05_rarm;
        pending = RS05_IsMechanicalZeroCalibrationPending(m); at_zero = m->feedback_valid && fabsf(m->single_position) <= RS05_ZERO_POSITION_TOLERANCE_RAD;
    }
    bool calibration_complete;
    if (joint == ARM_JOINT_ROOT && arm == ARM_RARM_INDEX)
        calibration_complete = !pending && at_zero;
    else if (joint == ARM_JOINT_ROTATION && arm < 2U)
        calibration_complete = !pending && at_zero;
    else
        calibration_complete = !pending && at_zero;
    if (arm_joint_zero_calibration[arm][joint] != 0U && calibration_complete)
    {
        if (joint == ARM_JOINT_ROTATION)
            RS05_CompleteMechanicalZeroCalibration(arm == ARM_LARM_INDEX ? &rs05_larm : &rs05_rarm);
        else if (joint == ARM_JOINT_ROOT && arm == ARM_RARM_INDEX)
            RS01_CompleteSoftwareZeroCalibration(&rs01_rarm);
        arm_joint_zero_calibration[arm][joint] = 0U;
        zero_calibration_previous[arm][joint] = 0U;
    }
}

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static float Upper_LogicalToMotorAngle(uint8_t arm, arm_joint_t joint, float degrees)
{
    float motor_rad;
    if (joint == ARM_JOINT_ROOT && arm == ARM_LARM_INDEX)
    {
        motor_rad = (degrees * 45.0f / 14.0f) * ARM_DEG_TO_RAD - BR_LEFT_ROOT_START_RAD;
        motor_rad -= upper_feedback_angle_offset[arm][joint];
        return motor_rad / BR_LEFT_ROOT_JOINT_PER_OUTPUT * ARM_RAD_TO_DEG;
    }
    if (joint == ARM_JOINT_SHOULDER)
        motor_rad = degrees * 36.0f / 20.0f * ARM_DEG_TO_RAD;
    else
        motor_rad = degrees * ARM_DEG_TO_RAD;
    motor_rad -= upper_feedback_angle_offset[arm][joint];
    return motor_rad * ARM_RAD_TO_DEG;
}

static float Upper_ApplyFeedbackLimit(uint8_t arm, arm_joint_t joint, float target)
{
    const float feedback = arm_feedback_angle[arm][joint]; /* 按执行器和关节索引存储的反馈角度 */
    const float minimum = arm_joint_min_deg[arm][joint]; /* 按左右机械臂索引存储的控制状�?*/
    const float maximum = arm_joint_max_deg[arm][joint]; /* 按左右机械臂索引存储的控制状�?*/
    if (!arm_zero_calibration_started[arm] ||
        arm_joint_zero_calibration[arm][ARM_JOINT_SHOULDER] != 0U ||
        arm_joint_zero_calibration[arm][ARM_JOINT_ELBOW] != 0U ||
        arm_joint_zero_calibration[arm][ARM_JOINT_WRIST] != 0U)
        return target;
    if (feedback <= minimum && target < feedback)
        return feedback;
    if (feedback >= maximum && target > feedback)
        return feedback;
    return target;
}

float Upper_ClampJointTarget(uint8_t arm, arm_joint_t joint, float degrees)
{
    if (arm >= 2U || joint >= ARM_JOINT_COUNT || !isfinite(degrees))
        return 0.0f;
    if (degrees < arm_joint_min_deg[arm][joint])
        return arm_joint_min_deg[arm][joint];
    if (degrees > arm_joint_max_deg[arm][joint])
        return arm_joint_max_deg[arm][joint];
    return degrees;
}

static void telemetry(upper_board_t *board, unsigned joint, float p, float v, float t, float temp, unsigned fault,
                      uint32_t now)
{
    board->joint_mrad[joint] = (int16_t)clampf(p * 1000.0f, -32768.0f, 32767.0f);
    board->speed_centi_rad_s[joint] = (int16_t)clampf(v * 100.0f, -32768.0f, 32767.0f);
    board->torque_centi_nm[joint] = (int16_t)clampf(t * 100.0f, -32768.0f, 32767.0f);
    board->temperature_c[joint] = (int16_t)clampf(temp, -32768.0f, 32767.0f);
    board->fault[joint] = (uint16_t)fault;
    board->last_tick = now;
    board->frame_count++;
}

static void Upper_ConfigurePidGains(pid_t *pid, float kp, float ki, float kd)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

static void Upper_ConfigureM2006Gains(void)
{
    Upper_ConfigurePidGains(&m2006_dcup[0].position_pid, br_m2006_cup0_position_kp, br_m2006_cup0_position_ki, br_m2006_cup0_position_kd);
    Upper_ConfigurePidGains(&m2006_dcup[0].speed_pid, br_m2006_cup0_speed_kp, br_m2006_cup0_speed_ki, br_m2006_cup0_speed_kd);
    Upper_ConfigurePidGains(&m2006_ucup[0].position_pid, br_m2006_cup0_position_kp, br_m2006_cup0_position_ki, br_m2006_cup0_position_kd);
    Upper_ConfigurePidGains(&m2006_ucup[0].speed_pid, br_m2006_cup0_speed_kp, br_m2006_cup0_speed_ki, br_m2006_cup0_speed_kd);
    Upper_ConfigurePidGains(&m2006_dcup[1].position_pid, br_m2006_cup1_position_kp, br_m2006_cup1_position_ki, br_m2006_cup1_position_kd);
    Upper_ConfigurePidGains(&m2006_dcup[1].speed_pid, br_m2006_cup1_speed_kp, br_m2006_cup1_speed_ki, br_m2006_cup1_speed_kd);
    float root_gain = arm_motor_gain_enable[ARM_LARM_INDEX][0] != 0U ? 1.0f : 0.0f;
    Upper_ConfigurePidGains(&m2006_larm.position_pid, br_root_m2006_position_kp * root_gain,
                            br_root_m2006_position_ki, br_root_m2006_position_kd * root_gain);
    Upper_ConfigurePidGains(&m2006_larm.speed_pid, br_root_m2006_speed_kp * root_gain,
                            br_root_m2006_speed_ki, br_root_m2006_speed_kd * root_gain);
    m2006_ucup[0].max_output_angle_deg = BR_M2006_UPPER_CUP_ID2_MAX_DEG;
    m2006_dcup[0].max_output_angle_deg = BR_M2006_LOWER_CUP_ID2_MAX_DEG;
}

void Upper_BindMotors(upper_t *upper)
{
    if (upper == NULL)
        return;

    Upper_ApplyTrajectoryTimes();
    rs00_larm[0].damping_kd = 2.0f;
    rs00_larm[1].damping_kd = 4.0f;
    rs00_rarm[0].damping_kd = 2.0f;
    rs00_rarm[1].damping_kd = 4.0f;
    rs05_ucup.mit_kp = br_el05_ucup_mit_kp;
    rs05_ucup.mit_kd = br_el05_ucup_mit_kd;
    rs05_ucup.accel_limit_rad_s2 = BR_EL05_UCUP_TRAJECTORY_MAX_ACCEL_RAD_S2;
    j4310_ucup.mit_kp = br_j4310_ucup_mit_kp;
    j4310_ucup.mit_kd = br_j4310_ucup_mit_kd;
    j4310_ucup.trajectory_time_s = br_j4310_ucup_trajectory_time_s;
    m3508_dcup[0].trajectory_time_s = BR_AUX_M3508_TRAJECTORY_TIME_S;
    m2006_dcup[0].trajectory_time_s = BR_M2006_CUP0_TRAJECTORY_TIME_S;
    m2006_ucup[0].trajectory_time_s = BR_M2006_CUP0_TRAJECTORY_TIME_S;
    m2006_dcup[0].trajectory_enabled = BR_M2006_CUP0_USE_QUINTIC != 0U;
    m2006_ucup[0].trajectory_enabled = BR_M2006_CUP0_USE_QUINTIC != 0U;
    m2006_dcup[1].trajectory_time_s = BR_M2006_CUP1_TRAJECTORY_TIME_S;
    m2006_dcup[1].trajectory_enabled = BR_M2006_CUP1_USE_QUINTIC != 0U;
    m2006_dcup[0].speed_limit_rad_s = BR_M2006_CUP0_TRAJECTORY_MAX_SPEED_RAD_S;
    m2006_dcup[0].accel_limit_rad_s2 = BR_M2006_CUP0_TRAJECTORY_MAX_ACCEL_RAD_S2;
    m2006_ucup[0].speed_limit_rad_s = BR_M2006_CUP0_TRAJECTORY_MAX_SPEED_RAD_S;
    m2006_ucup[0].accel_limit_rad_s2 = BR_M2006_CUP0_TRAJECTORY_MAX_ACCEL_RAD_S2;
    m2006_dcup[1].speed_limit_rad_s = BR_M2006_CUP1_TRAJECTORY_MAX_SPEED_RAD_S;
    m2006_dcup[1].accel_limit_rad_s2 = BR_M2006_CUP1_TRAJECTORY_MAX_ACCEL_RAD_S2;
    m2006_dcup[0].speed_ramp_accel_rad_s2 = BR_M2006_SPEED_RAMP_ACCEL_RAD_S2;
    m2006_ucup[0].speed_ramp_accel_rad_s2 = BR_M2006_SPEED_RAMP_ACCEL_RAD_S2;
    Upper_ConfigureM2006Gains();
    upper->arm[0] = (arm_group_t){&rs05_larm, &j4310_larm, &rs00_larm[1], &rs00_larm[0], &m2006_larm, NULL};
    upper->arm[1] = (arm_group_t){&rs05_rarm, &j4310_rarm, &rs00_rarm[1], &rs00_rarm[0], NULL, &rs01_rarm};
    last_service_tick = 0U;
    memset(zero_calibration_previous, 0, sizeof(zero_calibration_previous));
}

void Upper_OnFrame(upper_t *upper, const can_frame_t *frame)
{
    uint32_t now = HAL_GetTick();
    unsigned a;
    if (upper == NULL || frame == NULL)
        return;
    for (a = 0U; a < 2U; a++)
    {
        rs00_t *rs00 = a == 0U ? rs00_larm : rs00_rarm;
        rs05_t *rs05 = a == 0U ? &rs05_larm : &rs05_rarm;
        j4310_t *j4310 = a == 0U ? &j4310_larm : &j4310_rarm;
        if (RS00_OnFrame(&rs00[0], frame)) { arm_feedback_angle[a][ARM_JOINT_SHOULDER] = Upper_TrackFeedbackRadians(a, ARM_JOINT_SHOULDER, rs00[0].position) * ARM_RAD_TO_DEG * 20.0f / 36.0f; telemetry(&upper->board[a], ARM_JOINT_SHOULDER, rs00[0].position, rs00[0].velocity, rs00[0].torque, rs00[0].temperature_c, rs00[0].fault, now); return; }
        if (RS00_OnFrame(&rs00[1], frame)) { arm_feedback_angle[a][ARM_JOINT_ELBOW] = Upper_TrackFeedbackRadians(a, ARM_JOINT_ELBOW, rs00[1].position) * ARM_RAD_TO_DEG; telemetry(&upper->board[a], ARM_JOINT_ELBOW, rs00[1].position, rs00[1].velocity, rs00[1].torque, rs00[1].temperature_c, rs00[1].fault, now); return; }
        if (J4310_OnFrame(j4310, frame)) { arm_feedback_angle[a][ARM_JOINT_WRIST] = Upper_TrackFeedbackRadians(a, ARM_JOINT_WRIST, j4310->feedback.position_rad) * ARM_RAD_TO_DEG; telemetry(&upper->board[a], ARM_JOINT_WRIST, j4310->feedback.position_rad, j4310->feedback.speed_rad_s, j4310->feedback.torque_nm, j4310->feedback.mos_temperature, j4310->feedback.state, now); return; }
        if (RS05_OnFrame(rs05, frame)) { arm_feedback_angle[a][ARM_JOINT_ROTATION] = Upper_TrackFeedbackRadians(a, ARM_JOINT_ROTATION, rs05->position) * ARM_RAD_TO_DEG; telemetry(&upper->board[a], ARM_JOINT_ROTATION, rs05->position, rs05->velocity, rs05->torque, rs05->temperature_c, rs05->fault, now); return; }
    }
    if (M2006_OnFrame(&m2006_larm, frame))
    {
        arm_feedback_angle[ARM_LARM_INDEX][ARM_JOINT_ROOT] = Upper_TrackFeedbackRadians(ARM_LARM_INDEX, ARM_JOINT_ROOT, m2006_larm.position_rad) * ARM_RAD_TO_DEG * 14.0f / 45.0f;
        telemetry(&upper->board[0], ARM_JOINT_ROOT, m2006_larm.position_rad, m2006_larm.speed_rad_s,
                  m2006_larm.current_raw * M2006_CURRENT_SCALE * BR_LEFT_ROOT_NM_PER_A, 0, 0, now);
        return;
    }
    if (RS01_OnFrame(&rs01_rarm, frame))
    {
        arm_feedback_angle[ARM_RARM_INDEX][ARM_JOINT_ROOT] = Upper_TrackFeedbackRadians(ARM_RARM_INDEX, ARM_JOINT_ROOT, rs01_rarm.position) * ARM_RAD_TO_DEG;
        telemetry(&upper->board[1], ARM_JOINT_ROOT, rs01_rarm.position, rs01_rarm.velocity, rs01_rarm.torque, 0,
                  rs01_rarm.fault, now);
    }
}

static rs_mode_t Upper_ToRsMode(arm_mode_t mode)
{
    switch (mode)
    {
    case ARM_MODE_DAMPING: return RS_MODE_DAMPING;
    case ARM_MODE_SPEED: return RS_MODE_SPEED;
    case ARM_MODE_POSITION: return RS_MODE_POSITION;
    case ARM_MODE_MIT: return RS_MODE_MIT;
    case ARM_MODE_STOP:
    default: return RS_MODE_STOP;
    }
}

static j4310_mode_t Upper_ToJ4310Mode(arm_mode_t mode)
{
    switch (mode)
    {
    case ARM_MODE_DAMPING: return J4310_MODE_DAMPING;
    case ARM_MODE_SPEED: return J4310_MODE_SPEED;
    case ARM_MODE_POSITION: return J4310_MODE_POSITION;
    case ARM_MODE_MIT: return J4310_MODE_MIT;
    case ARM_MODE_STOP:
    default: return J4310_MODE_STOP;
    }
}

static bool Upper_ArmTemperatureSafe(unsigned arm)
{
    rs00_t *rs00 = arm == ARM_LARM_INDEX ? rs00_larm : rs00_rarm;
    rs05_t *rs05 = arm == ARM_LARM_INDEX ? &rs05_larm : &rs05_rarm;
    j4310_t *j4310 = arm == ARM_LARM_INDEX ? &j4310_larm : &j4310_rarm;
    rs01_t *rs01 = &rs01_rarm;
    if (!j4310->feedback.received) return true;
    if (rs00[0].temperature_c >= ARM_OVERTEMP_CLEAR_TEMPERATURE_C ||
        rs00[1].temperature_c >= ARM_OVERTEMP_CLEAR_TEMPERATURE_C ||
        rs05->temperature_c >= ARM_OVERTEMP_CLEAR_TEMPERATURE_C ||
        j4310->feedback.mos_temperature >= ARM_OVERTEMP_CLEAR_TEMPERATURE_C ||
        j4310->feedback.rotor_temperature >= ARM_OVERTEMP_CLEAR_TEMPERATURE_C)
        return false;
    return arm == ARM_LARM_INDEX || rs01->temperature_c < ARM_OVERTEMP_CLEAR_TEMPERATURE_C;
}

static bool Upper_ArmTemperatureOverLimit(unsigned arm)
{
    rs00_t *rs00 = arm == ARM_LARM_INDEX ? rs00_larm : rs00_rarm;
    rs05_t *rs05 = arm == ARM_LARM_INDEX ? &rs05_larm : &rs05_rarm;
    j4310_t *j4310 = arm == ARM_LARM_INDEX ? &j4310_larm : &j4310_rarm;
    rs01_t *rs01 = &rs01_rarm;
    if (!j4310->feedback.received) return false;
    return rs00[0].temperature_c > ARM_OVERTEMP_TRIP_TEMPERATURE_C ||
           rs00[1].temperature_c > ARM_OVERTEMP_TRIP_TEMPERATURE_C ||
           rs05->temperature_c > ARM_OVERTEMP_TRIP_TEMPERATURE_C ||
           j4310->feedback.mos_temperature > ARM_OVERTEMP_TRIP_TEMPERATURE_C ||
           j4310->feedback.rotor_temperature > ARM_OVERTEMP_TRIP_TEMPERATURE_C ||
           (arm == ARM_RARM_INDEX && rs01->temperature_c > ARM_OVERTEMP_TRIP_TEMPERATURE_C);
}

static void Upper_SyncArmEnableMode(bool enabled)
{
    for (unsigned arm = 0U; arm < 2U; ++arm)
    {
        for (unsigned joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
        {
            if (arm == ARM_LARM_INDEX && joint == ARM_JOINT_ROOT)
                arm_mode[arm][joint] = enabled ? ARM_MODE_POSITION : ARM_MODE_DAMPING;
            else
                arm_mode[arm][joint] = enabled ? ARM_MODE_MIT : ARM_MODE_DAMPING;
        }
    }
}

static void Upper_ApplyRecoveryState(unsigned arm, bool active)
{
    rs00_t *rs00 = arm == ARM_LARM_INDEX ? rs00_larm : rs00_rarm;
    rs05_t *rs05 = arm == ARM_LARM_INDEX ? &rs05_larm : &rs05_rarm;
    j4310_t *j4310 = arm == ARM_LARM_INDEX ? &j4310_larm : &j4310_rarm;
    rs00[0].recovery_trajectory = active;
    rs00[1].recovery_trajectory = active;
    rs05->recovery_trajectory = active;
    j4310->recovery_trajectory = active;
    if (arm == ARM_LARM_INDEX) m2006_larm.recovery_trajectory = active;
    else rs01_rarm.recovery_trajectory = active;
    if (active)
    {
        for (unsigned joint = 0U; joint < ARM_JOINT_COUNT; joint++)
        {
            arm_mode[arm][joint] = (arm_enable != 0U) ? ARM_MODE_MIT : ARM_MODE_DAMPING;
            arm_target[arm][joint] = Upper_ClampJointTarget(arm, (arm_joint_t)joint, arm_pose_pd11[arm][joint]);
        }
    }
}

bool Upper_IsArmOvertemperature(uint8_t arm)
{
    return arm < 2U && arm_overtemp_latched[arm];
}
static void apply_arm_motor(void *motor, unsigned arm, arm_joint_t joint, float tau)
{
    arm_mode_t mode = arm_mode[arm][joint];
    float logical_target = Upper_ClampJointTarget((uint8_t)arm, joint, arm_target[arm][joint]);
    logical_target = Upper_ApplyFeedbackLimit((uint8_t)arm, joint, logical_target);
    float target = Upper_LogicalToMotorAngle((uint8_t)arm, joint, logical_target);

    if (joint == ARM_JOINT_ROOT)
    {
        tau = mode == ARM_MODE_MIT ? br_mit_tau[arm][joint] : 0.0f;
        if (arm == ARM_LARM_INDEX)
        {
            m2006_t *root_motor = (m2006_t *)motor;
            (void)mode;
            (void)tau;
            M2006_SetTargetDeferred(root_motor, M2006_MODE_POSITION, target);
        }
        else if (arm == ARM_RARM_INDEX)
        {
            rs01_t *root_motor = (rs01_t *)motor;
            if (mode == ARM_MODE_MIT)
                RS01_SetTargetMIT(root_motor, RS_MODE_MIT, tau, target);
            else
                RS01_SetTargetBasic(root_motor, Upper_ToRsMode(mode), target);
        }
        return;
    }

    if (joint == ARM_JOINT_SHOULDER || joint == ARM_JOINT_ELBOW)
    {
        rs00_t *m = (rs00_t *)motor;
        if (joint == ARM_JOINT_SHOULDER)
            tau *= 20.0f / 36.0f;
        m->tau_ff_nm = tau;
        if (mode == ARM_MODE_MIT) RS00_SetTargetMIT(m, RS_MODE_MIT, tau, target);

        else RS00_SetTargetBasic(m, Upper_ToRsMode(mode), target);
    }
    else if (joint == ARM_JOINT_WRIST)
    {
        j4310_t *m = (j4310_t *)motor;
        if (mode == ARM_MODE_MIT) J4310_SetTargetMIT(m, J4310_MODE_MIT, tau, target);

        else J4310_SetTargetBasic(m, Upper_ToJ4310Mode(mode), target);
    }
    else if (joint == ARM_JOINT_ROTATION)
    {
        rs05_t *m = (rs05_t *)motor;
        m->tau_ff_nm = tau;
        if (mode == ARM_MODE_MIT) RS05_SetTargetMIT(m, RS_MODE_MIT, tau, target);

        else RS05_SetTargetBasic(m, Upper_ToRsMode(mode), target);
    }
}
void Upper_Service(uint32_t now) {
  static bool previous_control_requested;
  static bool control_request_initialized;
  Upper_ApplyTrajectoryTimes();
  float dt =
      last_service_tick == 0U ? 0.002f : (now - last_service_tick) * 0.001f;
  unsigned a;
  if (dt <= 0.0f || dt > 0.02f)
    dt = 0.002f;
  last_service_tick = now;
  configure_motor_gains();
  for (a = 0U; a < 2U; a++) {
    if (ARM_OVERTEMP_PROTECTION_ENABLED != 0U) {
      if (arm_overtemp_latched[a] && Upper_ArmTemperatureSafe(a))
        arm_overtemp_latched[a] = false;
      else if (!arm_overtemp_latched[a] && Upper_ArmTemperatureOverLimit(a))
        arm_overtemp_latched[a] = true;
    } else {
      arm_overtemp_latched[a] = false;
    }
    Upper_ApplyRecoveryState(a, arm_overtemp_latched[a]);
  }
  Upper_ConfigureM2006Gains();
  for (a = 0U; a < 2U; a++)
    for (unsigned zero_joint = 0U; zero_joint < ARM_JOINT_COUNT; zero_joint++)
      Upper_ZeroCalibrationRequest(a, zero_joint);
  {
    bool control_requested = arm_enable != 0U;
    if (!control_request_initialized || previous_control_requested != control_requested)
    {
      Upper_SyncArmEnableMode(control_requested);
      previous_control_requested = control_requested;
      control_request_initialized = true;
    }
    for (a = 0U; a < 2U; a++) {
    bool root_enabled = control_requested &&
                         arm_joint_zero_calibration[a][ARM_JOINT_ROOT] == 0U;
    bool shoulder_enabled = control_requested &&
                             arm_joint_zero_calibration[a][ARM_JOINT_SHOULDER] == 0U;
    bool elbow_enabled = control_requested &&
                          arm_joint_zero_calibration[a][ARM_JOINT_ELBOW] == 0U;
    bool wrist_enabled = control_requested &&
                          arm_joint_zero_calibration[a][ARM_JOINT_WRIST] == 0U;
    bool rotation_enabled = control_requested &&
                             arm_joint_zero_calibration[a][ARM_JOINT_ROTATION] == 0U;
    for (unsigned target_joint = 0U; target_joint < ARM_JOINT_COUNT; ++target_joint)
        arm_target[a][target_joint] = Upper_ClampJointTarget(a, (arm_joint_t)target_joint, arm_target[a][target_joint]);
    float q[BR_ARM_DOF] = {0}, q_deg[BR_ARM_DOF] = {0}, tau[BR_ARM_DOF] = {0}; /* 按索引存储�??q 数据数组 */
    rs00_t *rs00 = a == 0U ? rs00_larm : rs00_rarm;
    rs05_t *rs05 = a == 0U ? &rs05_larm : &rs05_rarm;
    j4310_t *j4310 = a == 0U ? &j4310_larm : &j4310_rarm;

    arm_debug_online[a] = (rs00[0].feedback_valid && rs00[1].feedback_valid &&
                           rs05->feedback_valid && j4310->feedback.received &&
                           (a == ARM_LARM_INDEX ? m2006_larm.feedback_online : rs01_rarm.feedback_valid)) ? 1U : 0U;
    uint8_t ik_success = 0U;
    uint8_t ik_target_valid = 0U;
    uint8_t ik_target_source = 0U;
    for (unsigned joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
      bool feedback_valid = false;
      if (joint == ARM_JOINT_ROOT)
        feedback_valid = a == ARM_LARM_INDEX ? m2006_larm.feedback_online : rs01_rarm.feedback_valid;
      else if (joint == ARM_JOINT_SHOULDER || joint == ARM_JOINT_ELBOW)
        feedback_valid = rs00[joint == ARM_JOINT_SHOULDER ? 0 : 1].feedback_valid;
      else if (joint == ARM_JOINT_WRIST)
        feedback_valid = j4310->feedback.received;
      else if (joint == ARM_JOINT_ROTATION)
        feedback_valid = rs05->feedback_valid;
      if (feedback_valid && !startup_hold_latched[a][joint])
      {
        arm_target[a][joint] = 0.0f;
        arm_mode[a][joint] = (arm_enable != 0U) ? ARM_MODE_MIT : ARM_MODE_DAMPING;
        startup_hold_latched[a][joint] = true;
      }
    }

    q_deg[0] = arm_feedback_angle[a][ARM_JOINT_ROOT];
    q_deg[1] = arm_feedback_angle[a][ARM_JOINT_SHOULDER];
    q_deg[2] = arm_feedback_angle[a][ARM_JOINT_ELBOW];
    q_deg[3] = arm_feedback_angle[a][ARM_JOINT_WRIST];
    q_deg[4] = arm_feedback_angle[a][ARM_JOINT_ROTATION];
    for (unsigned joint = 0U; joint < BR_ARM_DOF; joint++)
      q[joint] = q_deg[joint] * ARM_DEG_TO_RAD;
    if (arm_ik_enable[a] == 0U || arm_overtemp_latched[a])
    {
      arm_ik_has_valid_target[a] = false;
      arm_ik_tool_pitch_valid[a] = false;
    }
    else if (arm_ik_hold_requested[a]
                       ? (root_enabled && shoulder_enabled && elbow_enabled && wrist_enabled &&
                          Upper_HoldArmIK(a, q, q_deg))
                       : Upper_UpdateArmIK(a, q, dt))
    {
      ik_success = 1U;
      ik_target_valid = 1U;
      ik_target_source = 2U;
    }
    arm_debug_ik_success[a] = ik_success;
    arm_debug_ik_target_valid[a] = ik_target_valid;
    arm_debug_target_source[a] = ik_target_source;
    if (arm_overtemp_latched[a])
      Upper_ApplyRecoveryState(a, true);
    bool bypass_trajectory = arm_ik_enable[a] != 0U && !arm_overtemp_latched[a] && arm_ik_trajectory_bypass[a]; /* 按左右机械臂索引存储的控制状�?*/
    if (a != ARM_LARM_INDEX)
      rs01_rarm.trajectory_bypass = bypass_trajectory;
    rs00[0].trajectory_bypass = bypass_trajectory;
    rs00[1].trajectory_bypass = bypass_trajectory;
    rs05->trajectory_bypass = bypass_trajectory;
    j4310->trajectory_bypass = bypass_trajectory;
    upper_state.board[a].online = arm_debug_online[a] != 0U;
    br_gravity_models[a].payload_mass_kg = 0.174f;
    upper_state.board[a].gravity_ready =
        BR_GravityEvaluate(&br_gravity_models[a], q, false, tau, NULL);
    float end_position_m[3]; /* 按索引存储�??end_position_m 数据数组 */
    if (!BR_ForwardKinematics(&br_gravity_models[a], q, end_position_m)) {
      arm_end_position_world[a][0] = 0.0f;
      arm_end_position_world[a][1] = 0.0f;
      arm_end_position_world[a][2] = 0.0f;
    } else {
      Upper_ShoulderPositionToRootCm(end_position_m, (float *)arm_end_position_world[a]);
    }
    if (!upper_state.board[a].gravity_ready)
      memset(tau, 0, sizeof(tau));
    if (a == ARM_LARM_INDEX)
    {

      if (larm_manual_tau_enable != 0U)
      {
        tau[ARM_JOINT_SHOULDER] = larm_shoulder_tau_nm;
        tau[ARM_JOINT_ELBOW] = larm_elbow_tau_nm;
        tau[ARM_JOINT_WRIST] = larm_wrist_tau_nm;
        tau[ARM_JOINT_ROTATION] = larm_rotation_tau_nm;
      }
    }
    else
    {
      if (rarm_manual_tau_enable != 0U)
      {
        tau[ARM_JOINT_SHOULDER] = rarm_shoulder_tau_nm;
        tau[ARM_JOINT_ELBOW] = rarm_elbow_tau_nm;
        tau[ARM_JOINT_WRIST] = rarm_wrist_tau_nm;
        tau[ARM_JOINT_ROTATION] = rarm_rotation_tau_nm;
      }
    }
    if (arm_ik_enable[a] != 0U && arm_ik_hold_requested[a] && !arm_overtemp_latched[a])
      root_enabled = shoulder_enabled = elbow_enabled = wrist_enabled = false;
    if (!root_enabled)
      if (a == ARM_LARM_INDEX) M2006_SetTargetDeferred(&m2006_larm, M2006_MODE_DAMPING, 0);
      else RS01_SetTargetBasic(&rs01_rarm, RS_MODE_DAMPING, 0);
    else
      apply_arm_motor(a == ARM_LARM_INDEX ? (void *)&m2006_larm : (void *)&rs01_rarm, a, ARM_JOINT_ROOT, 0.0f);
    if (!shoulder_enabled) RS00_SetTargetBasic(&rs00[0], RS_MODE_DAMPING, 0);
    else apply_arm_motor(&rs00[0], a, ARM_JOINT_SHOULDER, tau[1]);
    if (!elbow_enabled) RS00_SetTargetBasic(&rs00[1], RS_MODE_DAMPING, 0);
    else apply_arm_motor(&rs00[1], a, ARM_JOINT_ELBOW, tau[2]);
    if (!wrist_enabled)
    {
      /* 禁用机械臂时清除上电保持请求，避??J4310_Service 将阻尼重新改�?MIT??*/
      j4310->startup_hold_pending = false;
      j4310->startup_hold_active = false;
      J4310_SetTargetBasic(j4310, J4310_MODE_DAMPING, 0);
    }
    else apply_arm_motor(j4310, a, ARM_JOINT_WRIST, tau[3]);
    if (!rotation_enabled) RS05_SetTargetBasic(rs05, RS_MODE_DAMPING, 0);
    else apply_arm_motor(rs05, a, ARM_JOINT_ROTATION, tau[4]);
    RS00_Service(&rs00[0]);
    RS00_Service(&rs00[1]);
    RS05_Service(rs05);
    J4310_Service(j4310, tau[3], now);
    if (a == 1U)
      RS01_Service(&rs01_rarm);

    memcpy((void *)upper_state.board[a].gravity_tau_nm, tau, sizeof(tau));
    for (unsigned zero_joint = 0U; zero_joint < ARM_JOINT_COUNT; zero_joint++)
      Upper_ZeroCalibrationComplete(a, zero_joint);
    }
  }
  upper_larm_command_current = M2006_Calc(&m2006_larm, dt);
  upper_larm_command_tick = now;
}
