/* 两份配置中的参数只在本编译单元定义一次。 */
#define UPPER_CONFIG_IMPLEMENTATION
#include "arm_config.h"
#include "cup_config.h"
#undef UPPER_CONFIG_IMPLEMENTATION
#include "upper.h"
#include "cup_task.h"
#include "arm_task.h"
#include "my_main.h"
#include <math.h>
#include <string.h>

upper_t upper_state;

static const arm_motors_t motors[2] =
{
    [ARM_LARM_INDEX] = {.M2006 = &m2006_larm, .RS00 = rs00_larm, .J4310 = &j4310_larm, .RS05 = &rs05_larm},
    [ARM_RARM_INDEX] = {.RS01 = &rs01_rarm, .RS00 = rs00_rarm, .J4310 = &j4310_rarm, .RS05 = &rs05_rarm},
};

volatile float arm_ik_a4_target_deg[2] = {261.0f, 260.0f};

extern volatile float br_mit_tau[2][ARM_JOINT_COUNT]; /* 右根部使用任务层给定的前馈力矩。 */
extern volatile bool arm_zero_calibration_started[2];
extern volatile bool startup_hold_latched[2][ARM_JOINT_COUNT];
static bool zero_calibration_previous[2][ARM_JOINT_COUNT];
__ALIGNED(32) volatile float arm_feedback_angle[2][ARM_JOINT_COUNT];
volatile float arm_end_position_world[2][3];
volatile float arm_end_target_world[2][3];
volatile int16_t upper_larm_command_current;
volatile uint32_t upper_larm_command_tick;
volatile uint8_t arm_ik_enable[2] = {0U, 0U};
volatile uint8_t arm_ik_vertical_enabled[2];
volatile uint8_t arm_ik_second_rs00_prefer_small[2];
static bool arm_ik_applied_prefer_small[2];
static float arm_ik_tool_pitch_rad[2];
static bool arm_ik_tool_pitch_valid[2];
static volatile uint16_t arm_ik_jog;
static float arm_ik_last_valid_cm[2][3];
static bool arm_ik_has_valid_target[2];
static volatile bool arm_ik_hold_requested[2];
static bool arm_ik_trajectory_bypass[2] = {false, false}; /* IK 控制下是否跳过五次多项式规划 */
static bool arm_ik_fixed_target[2]; /* 是否锁定一次性IK关节目标 */
static float upper_feedback_angle_offset[2][ARM_JOINT_COUNT];
static bool upper_feedback_initialized[2][ARM_JOINT_COUNT];
static uint32_t last_service_tick;
static arm_temp_phase_t arm_temp_phase[2];
static uint32_t arm_return_start_ms[2];
static volatile bool arm_pd13_return_active[2];

static float Upper_FeedbackDegrees(unsigned arm, arm_joint_t joint, float raw)
{
    if (arm >= 2U || joint >= ARM_JOINT_COUNT || !isfinite(raw))
        return 0.0f;
    if (!upper_feedback_initialized[arm][joint])
    {
        const float normalized = BR_NormalizeRadians(raw);
        upper_feedback_angle_offset[arm][joint] = normalized - raw;
        upper_feedback_initialized[arm][joint] = true;
        return BR_MotorToJointDeg(arm, joint, normalized);
    }
    return BR_MotorToJointDeg(arm, joint, raw + upper_feedback_angle_offset[arm][joint]);
}

static void Upper_ApplyArmTrajectoryTimes(uint8_t arm)
{
    const volatile arm_trajectory_times_t *times =
        arm_pd13_return_active[arm] ? &arm_trajectory.pd13_return : &arm_trajectory.normal;
    const arm_motors_t *m = &motors[arm];

    if (arm == ARM_LARM_INDEX)
        m->M2006->trajectory_time_s = times->root_m2006_time_s;
    else
        m->RS01->trajectory_time_s = times->root_rs01_time_s;
    m->RS00[0].trajectory_time_s = times->big_arm_rs00_time_s;
    m->RS00[1].trajectory_time_s = times->small_arm_rs00_time_s;
    m->J4310->trajectory_time_s = times->j4310_time_s;
    m->RS05->trajectory_time_s = times->rs05_time_s;
}

static void Upper_ApplyTrajectoryTimes(void)
{
    Upper_ApplyArmTrajectoryTimes(ARM_LARM_INDEX);
    Upper_ApplyArmTrajectoryTimes(ARM_RARM_INDEX);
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

void Upper_SetArmIKFixedTarget(uint8_t arm, bool enable)
{
    if (arm >= 2U)
        return;
    arm_ik_fixed_target[arm] = enable;
    if (!enable)
        arm_ik_hold_requested[arm] = false;
}

void Upper_SetArmPD13ReturnTrajectory(uint8_t arm, bool enable)
{
    if (arm > ARM_RARM_INDEX)
        return;
    arm_pd13_return_active[arm] = enable;
    Upper_ApplyArmTrajectoryTimes(arm);
}

bool Upper_IsArmIKTargetReachable(uint8_t arm, const volatile float target_cm[3])
{
    if (arm > ARM_RARM_INDEX)
        return false;
    return BR_IsTargetReachable(&br_gravity_models[arm], target_cm, arm_feedback_angle[arm],
                                arm_ik_a4_target_deg[arm], arm_ik_second_rs00_prefer_small[arm] != 0U);
}

void Upper_SetArmIKJog(uint8_t arm, uint8_t positive_axes, uint8_t negative_axes)
{
    if (arm < 2U)
    {
        unsigned axes = (positive_axes & 7U) | ((negative_axes & 7U) << 3U);
        arm_ik_jog = (uint16_t)(axes << (8U * arm));
    }
}

static bool Upper_HoldArmIK(unsigned arm, const br_arm_state_t *state, const float q_deg[BR_ARM_DOF])
{
    if (!state->pose_valid)
        return false;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool enabled = arm_ik_enable[arm] != 0U;
    if (enabled)
    {
        for (unsigned axis = 0U; axis < 3U; ++axis)
        {
            arm_end_target_world[arm][axis] = state->end_root_cm[axis];
            arm_ik_last_valid_cm[arm][axis] = state->end_root_cm[axis];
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

static bool Upper_UpdateArmIK(unsigned arm, const br_arm_state_t *state, float dt)
{
    float requested[3], candidate[3], target_deg[BR_ARM_DOF];
    uint32_t primask = __get_PRIMASK();
    if (arm_ik_fixed_target[arm] && arm_ik_has_valid_target[arm])
        return true;
    __disable_irq();
    const unsigned axes = (arm_ik_jog >> (8U * arm)) & 0x3FU;
    const bool vertical = arm_ik_vertical_enabled[arm] != 0U;
    const bool prefer_small = arm_ik_second_rs00_prefer_small[arm] != 0U;
    for (unsigned axis = 0U; axis < 3U; ++axis)
        requested[axis] = arm_end_target_world[arm][axis];
    __set_PRIMASK(primask);

    for (unsigned axis = 0U; axis < 3U; ++axis)
    {
        const int direction = (int)((axes >> axis) & 1U) - (int)((axes >> (axis + 3U)) & 1U);
        candidate[axis] = requested[axis] + ARM_IK_JOG_SPEED_CM_S * dt * (float)direction;
        if (axis == 1U)
            candidate[axis] = fmaxf(candidate[axis], fminf(requested[axis], 0.0f));
    }

    float pitch = 0.0f;
    bool pitch_unchanged = !vertical;
    if (!vertical)
        arm_ik_tool_pitch_valid[arm] = false;
    else
    {
        const float start_pitch = arm_ik_tool_pitch_valid[arm] ? arm_ik_tool_pitch_rad[arm] : state->pitch_rad;
        const float target_deg_a4 = arm_ik_a4_target_deg[arm];
        pitch = arm_ik_fixed_target[arm] ? target_deg_a4 * ARM_DEG_TO_RAD
                                         : BR_StepPitchRad(start_pitch, target_deg_a4, ARM_IK_PITCH_SPEED_RAD_S * dt);
        pitch_unchanged = arm_ik_tool_pitch_valid[arm] && pitch == start_pitch;
    }

    if (pitch_unchanged && arm_ik_has_valid_target[arm] && prefer_small == arm_ik_applied_prefer_small[arm] &&
        memcmp(candidate, arm_ik_last_valid_cm[arm], sizeof(candidate)) == 0 &&
        memcmp(candidate, requested, sizeof(candidate)) == 0)
        return true;

    const bool solved =
        BR_SolveRootIK(&br_gravity_models[arm], candidate, state->q_rad, target_deg, vertical, pitch, prefer_small);
    if (!solved)
    {
        if (arm_ik_has_valid_target[arm])
            memcpy(candidate, arm_ik_last_valid_cm[arm], sizeof(candidate));
        else if (state->pose_valid)
            memcpy(candidate, state->end_root_cm, sizeof(candidate));
        else
            return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    float current[3];
    for (unsigned axis = 0U; axis < 3U; ++axis)
        current[axis] = arm_end_target_world[arm][axis];
    bool committed = arm_ik_enable[arm] != 0U && !arm_ik_hold_requested[arm] &&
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
        }
    }
    __set_PRIMASK(primask);
    return committed && solved;
}

static rs_motor_t *Upper_RsJoint(unsigned arm, arm_joint_t joint)
{
    const arm_motors_t *m = &motors[arm];
    switch (joint)
    {
    case ARM_JOINT_ROOT:
        return m->RS01;
    case ARM_JOINT_SHOULDER:
        return &m->RS00[0];
    case ARM_JOINT_ELBOW:
        return &m->RS00[1];
    case ARM_JOINT_ROTATION:
        return m->RS05;
    default:
        return NULL;
    }
}

/* 仅在标定请求的上升沿停机并复位双环。 */
static void Upper_ZeroCalibrationRequest(unsigned arm, arm_joint_t joint)
{
    if (joint == ARM_JOINT_ROOT)
        return;
    bool active = arm_joint_zero_calibration[arm][joint] != 0U;
    bool start = active && !zero_calibration_previous[arm][joint];
    zero_calibration_previous[arm][joint] = active;
    if (!active)
        return;
    if (joint == ARM_JOINT_WRIST)
    {
        motors[arm].J4310->set_zero_position_request = 1U;
        return;
    }
    rs_motor_t *m = Upper_RsJoint(arm, joint);
    if (start)
    {
        RS_Stop(m);
        PID_Reset(&m->cascade_position_pid);
        PID_Reset(&m->cascade_speed_pid);
        if (joint == ARM_JOINT_ROTATION)
            RS05_StartMechanicalZeroCalibration(m);
    }
    if (joint != ARM_JOINT_ROTATION)
        m->set_zero_position_request = 1U;
}

static void Upper_ZeroCalibrationComplete(unsigned arm, arm_joint_t joint)
{
    if (joint == ARM_JOINT_ROOT || !arm_joint_zero_calibration[arm][joint])
        return;
    if (joint == ARM_JOINT_WRIST)
    {
        j4310_t *m = motors[arm].J4310;
        if (m->set_zero_position_request || !m->feedback.received ||
            !(fabsf(m->feedback.position_rad) <= J4310_ZERO_POSITION_TOLERANCE_RAD))
            return;
    }
    else
    {
        rs_motor_t *m = Upper_RsJoint(arm, joint);
        bool pending = joint == ARM_JOINT_ROTATION ? RS05_IsMechanicalZeroCalibrationPending(m)
                                                   : m->set_zero_position_request != 0U;
        if (pending || !m->feedback_valid || !(fabsf(m->single_position) <= RS_ZERO_POSITION_TOLERANCE_RAD))
            return;
        if (joint == ARM_JOINT_ROTATION)
            RS05_CompleteMechanicalZeroCalibration(m);
    }
    arm_joint_zero_calibration[arm][joint] = 0U;
    zero_calibration_previous[arm][joint] = 0U;
}

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static float Upper_ApplyFeedbackLimit(uint8_t arm, arm_joint_t joint, float target)
{
    const float feedback = arm_feedback_angle[arm][joint]; /* 按执行器和关节索引存储的反馈角度 */
    const float minimum = arm_joint_min_deg[arm][joint];
    const float maximum = arm_joint_max_deg[arm][joint];
    if (!arm_zero_calibration_started[arm] || arm_joint_zero_calibration[arm][ARM_JOINT_SHOULDER] != 0U ||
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

void configure_motor_gains(void)
{
    for (unsigned a = 0; a < 2U; ++a)
    {
        const arm_motors_t *m = &motors[a];
        const volatile uint8_t *enable = arm_pid.gain_enable[a];
        if (m->RS01)
        {
            m->RS01->mit_kp = enable[ARM_JOINT_ROOT] ? arm_pid.root_rs01_kp : 0.0f;
            m->RS01->mit_kd = enable[ARM_JOINT_ROOT] ? arm_pid.root_rs01_kd : 0.0f;
        }
        m->RS00[0].mit_kp = enable[ARM_JOINT_SHOULDER] ? arm_pid.shoulder_kp : 0.0f;
        m->RS00[0].mit_kd = enable[ARM_JOINT_SHOULDER] ? arm_pid.shoulder_kd : 0.0f;
        m->RS00[1].mit_kp = enable[ARM_JOINT_ELBOW] ? arm_pid.elbow_kp : 0.0f;
        m->RS00[1].mit_kd = enable[ARM_JOINT_ELBOW] ? arm_pid.elbow_kd : 0.0f;
        m->J4310->mit_kp = enable[ARM_JOINT_WRIST] ? arm_pid.wrist_kp : 0.0f;
        m->J4310->mit_kd = enable[ARM_JOINT_WRIST] ? arm_pid.wrist_kd : 0.0f;
        m->RS05->mit_kp = arm_pid.rotation_kp;
        m->RS05->mit_kd = arm_pid.rotation_kd;
    }
}

static void Upper_ConfigurePidGains(pid_t *pid, float kp, float ki, float kd)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

static m2006_t *const cup_axis0[] = {&m2006_dcup[0], &m2006_ucup[0]};

static void Upper_ConfigureM2006Gains(void)
{
    for (unsigned i = 0; i < 2U; i++)
    {
        Upper_ConfigurePidGains(&cup_axis0[i]->position_pid, cup_pid.m2006_cup0_position_kp, cup_pid.m2006_cup0_position_ki,
                                cup_pid.m2006_cup0_position_kd);
        Upper_ConfigurePidGains(&cup_axis0[i]->speed_pid, cup_pid.m2006_cup0_speed_kp, cup_pid.m2006_cup0_speed_ki,
                                cup_pid.m2006_cup0_speed_kd);
    }
    Upper_ConfigurePidGains(&m2006_dcup[1].position_pid, cup_pid.m2006_cup1_position_kp, cup_pid.m2006_cup1_position_ki,
                            cup_pid.m2006_cup1_position_kd);
    Upper_ConfigurePidGains(&m2006_dcup[1].speed_pid, cup_pid.m2006_cup1_speed_kp, cup_pid.m2006_cup1_speed_ki,
                            cup_pid.m2006_cup1_speed_kd);
    m2006_t *root = motors[ARM_LARM_INDEX].M2006;
    float root_gain = arm_pid.gain_enable[ARM_LARM_INDEX][0] != 0U ? 1.0f : 0.0f;
    Upper_ConfigurePidGains(&root->position_pid, arm_pid.root_m2006_position_kp * root_gain, arm_pid.root_m2006_position_ki,
                            arm_pid.root_m2006_position_kd * root_gain);
    Upper_ConfigurePidGains(&root->speed_pid, arm_pid.root_m2006_speed_kp * root_gain, arm_pid.root_m2006_speed_ki,
                            arm_pid.root_m2006_speed_kd * root_gain);
    m2006_ucup[0].max_output_angle_deg = BR_M2006_UPPER_CUP_ID2_MAX_DEG;
    m2006_dcup[0].max_output_angle_deg = BR_M2006_LOWER_CUP_ID2_MAX_DEG;
}

void Upper_BindMotors(upper_t *upper)
{
    if (upper == NULL)
        return;

    Upper_ApplyTrajectoryTimes();
    for (unsigned a = 0; a < 2U; ++a)
    {
        motors[a].RS00[0].damping_kd = arm_pid.shoulder_damping_kd;
        motors[a].RS00[1].damping_kd = arm_pid.elbow_damping_kd;
    }
    rs05_ucup.mit_kp = cup_pid.el05_ucup_mit_kp;
    rs05_ucup.mit_kd = cup_pid.el05_ucup_mit_kd;
    rs05_ucup.accel_limit_rad_s2 = cup_trajectory.el05_ucup_max_accel_rad_s2;
    j4310_ucup.mit_kp = cup_pid.j4310_ucup_mit_kp;
    j4310_ucup.mit_kd = cup_pid.j4310_ucup_mit_kd;
    j4310_ucup.trajectory_time_s = cup_trajectory.j4310_ucup_time_s;
    m3508_dcup[0].trajectory_time_s = cup_trajectory.aux_m3508_time_s;
    for (unsigned i = 0; i < 2U; i++)
    {
        m2006_t *m = cup_axis0[i];
        m->trajectory_time_s = cup_trajectory.m2006_cup0_time_s;
        m->trajectory_enabled = cup_trajectory.m2006_cup0_use_quintic != 0U;
        m->speed_limit_rad_s = cup_trajectory.m2006_cup0_max_speed_rad_s;
        m->accel_limit_rad_s2 = cup_trajectory.m2006_cup0_max_accel_rad_s2;
        m->speed_ramp_accel_rad_s2 = cup_trajectory.m2006_speed_ramp_accel_rad_s2;
    }
    m2006_dcup[1].trajectory_time_s = cup_trajectory.m2006_cup1_time_s;
    m2006_dcup[1].trajectory_enabled = cup_trajectory.m2006_cup1_use_quintic != 0U;
    m2006_dcup[1].speed_limit_rad_s = cup_trajectory.m2006_cup1_max_speed_rad_s;
    m2006_dcup[1].accel_limit_rad_s2 = cup_trajectory.m2006_cup1_max_accel_rad_s2;
    Upper_ConfigureM2006Gains();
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
        for (unsigned j = ARM_JOINT_SHOULDER; j < ARM_JOINT_COUNT; ++j)
        {
            if (j == ARM_JOINT_WRIST)
            {
                j4310_t *w = motors[a].J4310;
                if (!J4310_OnFrame(w, frame))
                    continue;
                arm_feedback_angle[a][j] = Upper_FeedbackDegrees(a, j, w->feedback.position_rad);
                telemetry(&upper->board[a], j, w->feedback.position_rad, w->feedback.speed_rad_s, w->feedback.torque_nm,
                          w->feedback.mos_temperature, w->feedback.state, now);
            }
            else
            {
                rs_motor_t *m = Upper_RsJoint(a, j);
                if (!RS_OnFrame(m, frame))
                    continue;
                arm_feedback_angle[a][j] = Upper_FeedbackDegrees(a, j, m->position);
                telemetry(&upper->board[a], j, m->position, m->velocity, m->torque, m->temperature_c, m->fault, now);
            }
            return;
        }
    }
    m2006_t *left = motors[ARM_LARM_INDEX].M2006;
    rs_motor_t *right = motors[ARM_RARM_INDEX].RS01;
    if (M2006_OnFrame(left, frame))
    {
        arm_feedback_angle[ARM_LARM_INDEX][ARM_JOINT_ROOT] =
            Upper_FeedbackDegrees(ARM_LARM_INDEX, ARM_JOINT_ROOT, left->position_rad);
        /* 左根部未标定电流与力矩的关系，力矩反馈填零。 */
        telemetry(&upper->board[0], ARM_JOINT_ROOT, left->position_rad, left->speed_rad_s,
                  0.0f, 0, 0, now);
        return;
    }
    if (RS_OnFrame(right, frame))
    {
        arm_feedback_angle[ARM_RARM_INDEX][ARM_JOINT_ROOT] = BR_MotorToJointDeg(ARM_RARM_INDEX, ARM_JOINT_ROOT, right->position);
        telemetry(&upper->board[1], ARM_JOINT_ROOT, right->position, right->velocity, right->torque, 0,
                  right->fault, now);
    }
}

/* 同一关节模式对应的两种驱动指令。 */
static const struct
{
    rs_mode_t rs;
    j4310_mode_t dm;
} driver_mode[] = {
    [ARM_MODE_STOP] = {RS_MODE_STOP, J4310_MODE_STOP},
    [ARM_MODE_DAMPING] = {RS_MODE_DAMPING, J4310_MODE_DAMPING},
    [ARM_MODE_SPEED] = {RS_MODE_SPEED, J4310_MODE_SPEED},
    [ARM_MODE_POSITION] = {RS_MODE_POSITION, J4310_MODE_POSITION},
    [ARM_MODE_MIT] = {RS_MODE_MIT, J4310_MODE_MIT}
};

/* 超过触发温度进入保护，所有测点低于恢复温度后才解除。 */
/* 任一有效测点可触发保护，解除时要求所有受监测电机反馈有效。 */
static bool Upper_TemperatureCondition(unsigned a, bool cooling, uint32_t now)
{
    const arm_motors_t *m = &motors[a];
    const rs_motor_t *rs[] = {&m->RS00[0], &m->RS00[1], m->RS05, m->RS01};
    for (unsigned i = 0; i < sizeof(rs) / sizeof(rs[0]); ++i)
    {
        if (!rs[i])
            continue;
        const float t = rs[i]->temperature_c;
        const bool valid = rs[i]->feedback_valid && (uint32_t)(now - rs[i]->last_feedback_tick) <= 50U && isfinite(t);
        if (cooling && (!valid || t >= ARM_OVERTEMP_CLEAR_TEMPERATURE_C))
            return false;
        if (!cooling && valid && t > ARM_OVERTEMP_TRIP_TEMPERATURE_C)
            return true;
    }
    const j4310_t *dm = m->J4310;
    if (!dm->feedback.received || dm->feedback.age_cycles > J4310_FEEDBACK_TIMEOUT_CYCLES)
        return false;
    const uint8_t mos = dm->feedback.mos_temperature;
    const uint8_t rotor = dm->feedback.rotor_temperature;
    if (cooling)
        return mos < ARM_OVERTEMP_CLEAR_TEMPERATURE_C && rotor < ARM_OVERTEMP_CLEAR_TEMPERATURE_C;
    return mos > ARM_OVERTEMP_TRIP_TEMPERATURE_C || rotor > ARM_OVERTEMP_TRIP_TEMPERATURE_C;
}

static arm_temp_phase_t Upper_TemperaturePhase(unsigned a, const float q_deg[ARM_JOINT_COUNT], uint32_t now)
{
    if (!ARM_OVERTEMP_PROTECTION_ENABLED)
        return ARM_TEMP_NORMAL;
    arm_temp_phase_t phase = arm_temp_phase[a];
    if (phase == ARM_TEMP_NORMAL && Upper_TemperatureCondition(a, false, now))
    {
        Arm_ApplySinglePose(a, arm_pose_pd11[a]);
        arm_return_start_ms[a] = now;
        phase = ARM_TEMP_RETURN;
    }
    if (phase == ARM_TEMP_RETURN)
    {
        if (Arm_SinglePoseReached(q_deg, arm_pose_pd11[a], (uint32_t)(now - arm_return_start_ms[a])))
            return ARM_TEMP_DAMPING;
    }
    else if (phase == ARM_TEMP_DAMPING && Upper_TemperatureCondition(a, true, now))
        return ARM_TEMP_NORMAL;
    return phase;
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

/* 只在进入回收时请求重新规划，后续周期沿已生成的轨迹运行。 */
static void Upper_SetRecoveryTrajectory(unsigned a, bool active)
{
    const arm_motors_t *m = &motors[a];
    rs_motor_t *rs[] = {&m->RS00[0], &m->RS00[1], m->RS05, m->RS01};
    for (unsigned i = 0; i < sizeof(rs) / sizeof(rs[0]); ++i)
    {
        if (!rs[i])
            continue;
        rs[i]->recovery_trajectory = active;
        if (active)
            rs[i]->trajectory_pending = true;
    }
    m->J4310->recovery_trajectory = active;
    if (active)
        m->J4310->trajectory_pending = true;
    if (m->M2006)
    {
        m->M2006->recovery_trajectory = active;
        if (active && m->M2006->trajectory_enabled)
            m->M2006->trajectory_pending = true;
    }
}

/* 所有关节共用使能和阻尼判断，驱动层负责各自的模式切换。 */
static void Upper_ApplyJoint(unsigned a, arm_joint_t j, bool enabled, float tau)
{
    const bool returning = arm_temp_phase[a] == ARM_TEMP_RETURN;
    arm_mode_t mode = enabled ? (returning ? ARM_MODE_MIT : arm_mode[a][j]) : ARM_MODE_DAMPING;
    float target = 0.0f;
    if (enabled)
    {
        float logical = Upper_ClampJointTarget(a, j, returning ? arm_pose_pd11[a][j] : arm_target[a][j]);
        target = BR_JointToMotorDeg(a, j, Upper_ApplyFeedbackLimit(a, j, logical), upper_feedback_angle_offset[a][j]);
    }
    if (j == ARM_JOINT_ROOT && a == ARM_LARM_INDEX)
    {
        M2006_SetTargetDeferred(motors[a].M2006, enabled ? M2006_MODE_POSITION : M2006_MODE_DAMPING, target);
        return;
    }
    if ((unsigned)mode >= sizeof(driver_mode) / sizeof(driver_mode[0]))
        mode = ARM_MODE_STOP;
    rs_motor_t *rs = Upper_RsJoint(a, j);
    if (j == ARM_JOINT_ROOT)
        tau = mode == ARM_MODE_MIT && !returning ? br_mit_tau[a][j] : 0.0f;
    else if (enabled && rs != NULL)
    {
        tau = BR_JointToMotorTorque(j, tau);
        rs->tau_ff_nm = tau;
    }

    if (mode == ARM_MODE_MIT)
    {
        if (rs != NULL)
            RS_SetTargetMIT(rs, driver_mode[mode].rs, tau, target);
        else
            J4310_SetTargetMIT(motors[a].J4310, driver_mode[mode].dm, tau, target);
    }
    else if (rs != NULL)
        RS_SetTargetBasic(rs, driver_mode[mode].rs, target);
    else
        J4310_SetTargetBasic(motors[a].J4310, driver_mode[mode].dm, target);
}

static bool Upper_UpdateFeedback(unsigned a, float q_deg[BR_ARM_DOF])
{
    const arm_motors_t *m = &motors[a];
    const bool valid[ARM_JOINT_COUNT] = {[ARM_JOINT_ROOT] = a == ARM_LARM_INDEX ? m->M2006->feedback_online
                                                                                : m->RS01->feedback_valid,
                                         [ARM_JOINT_SHOULDER] = m->RS00[0].feedback_valid,
                                         [ARM_JOINT_ELBOW] = m->RS00[1].feedback_valid,
                                         [ARM_JOINT_WRIST] = m->J4310->feedback.received,
                                         [ARM_JOINT_ROTATION] = m->RS05->feedback_valid};
    bool online = true;
    for (unsigned j = 0; j < ARM_JOINT_COUNT; ++j)
    {
        online = online && valid[j];
        if (valid[j] && !startup_hold_latched[a][j])
        {
            arm_target[a][j] = 0.0f;
            arm_mode[a][j] = arm_enable ? ARM_MODE_MIT : ARM_MODE_DAMPING;
            startup_hold_latched[a][j] = true;
        }
        q_deg[j] = arm_feedback_angle[a][j];
    }
    arm_debug_online[a] = online;
    upper_state.board[a].online = online;
    /* 整臂在线状态仍包含旋转轴，到位判断只需要前四轴反馈。 */
    return valid[ARM_JOINT_ROOT] && valid[ARM_JOINT_SHOULDER] && valid[ARM_JOINT_ELBOW] && valid[ARM_JOINT_WRIST];
}

static void Upper_ApplyManualTorque(unsigned a, float tau[BR_ARM_DOF])
{
    /* 手动覆盖保留根部关节原有的力矩。 */
    const volatile arm_manual_tau_t *manual = &arm_manual_tau[a];
    if (manual->enable != 0U)
    {
        tau[ARM_JOINT_SHOULDER] = manual->shoulder_tau_nm;
        tau[ARM_JOINT_ELBOW] = manual->elbow_tau_nm;
        tau[ARM_JOINT_WRIST] = manual->wrist_tau_nm;
        tau[ARM_JOINT_ROTATION] = manual->rotation_tau_nm;
    }
}

static void Upper_ServiceArm(unsigned a, bool control_requested, float dt, uint32_t now)
{
    const arm_motors_t *m = &motors[a];
    bool enabled[ARM_JOINT_COUNT];
    for (unsigned j = 0; j < ARM_JOINT_COUNT; ++j)
    {
        enabled[j] = control_requested && !arm_joint_zero_calibration[a][j];
        arm_target[a][j] = Upper_ClampJointTarget(a, j, arm_target[a][j]);
    }
    /* 保持、逆解回退和遥测共用同一帧的末端位置。 */
    float q_deg[BR_ARM_DOF];
    br_arm_state_t state;
    const bool pose_feedback_valid = Upper_UpdateFeedback(a, q_deg);
    BR_EvaluateArm(&br_gravity_models[a], q_deg, false, &state);
    upper_state.board[a].gravity_ready = state.gravity_valid;
    for (unsigned axis = 0; axis < 3U; ++axis)
        arm_end_position_world[a][axis] = state.end_root_cm[axis];

    const arm_temp_phase_t phase = Upper_TemperaturePhase(a, pose_feedback_valid ? q_deg : NULL, now);
    if (phase != arm_temp_phase[a])
    {
        Upper_SetRecoveryTrajectory(a, phase == ARM_TEMP_RETURN);
        arm_temp_phase[a] = phase;
    }
    const bool protected_arm = phase != ARM_TEMP_NORMAL;
    const bool damping = phase == ARM_TEMP_DAMPING;
    bool success = false;
    if (arm_ik_enable[a] == 0U || protected_arm)
    {
        arm_ik_has_valid_target[a] = false;
        arm_ik_tool_pitch_valid[a] = false;
    }
    else if (arm_ik_hold_requested[a])
    {
        success = enabled[ARM_JOINT_ROOT] && enabled[ARM_JOINT_SHOULDER] && enabled[ARM_JOINT_ELBOW] &&
                  enabled[ARM_JOINT_WRIST] && Upper_HoldArmIK(a, &state, q_deg);
    }
    else
        success = Upper_UpdateArmIK(a, &state, dt);
    arm_debug_ik_success[a] = success;
    arm_debug_ik_target_valid[a] = success;
    arm_debug_target_source[a] = protected_arm ? 1U : (success ? 2U : 0U);

    bool bypass_trajectory = arm_ik_enable[a] != 0U && !protected_arm && arm_ik_trajectory_bypass[a];
    if (a != ARM_LARM_INDEX)
        m->RS01->trajectory_bypass = bypass_trajectory;
    m->RS00[0].trajectory_bypass = bypass_trajectory;
    m->RS00[1].trajectory_bypass = bypass_trajectory;
    m->RS05->trajectory_bypass = bypass_trajectory;
    m->J4310->trajectory_bypass = bypass_trajectory;
    if (damping)
        memset(state.tau_nm, 0, sizeof(state.tau_nm));
    else if (!protected_arm)
        Upper_ApplyManualTorque(a, state.tau_nm);
    /* 等待锁定末端时，旋转关节仍可独立跟随目标。 */
    bool hold = arm_ik_enable[a] && arm_ik_hold_requested[a] && !protected_arm;
    for (unsigned j = 0; j < ARM_JOINT_COUNT; ++j)
        Upper_ApplyJoint(a, j, enabled[j] && !damping && (!hold || j == ARM_JOINT_ROTATION), state.tau_nm[j]);

    RS_Service(&m->RS00[0]);
    RS_Service(&m->RS00[1]);
    RS_Service(m->RS05);
    J4310_Service(m->J4310, state.tau_nm[ARM_JOINT_WRIST], now);
    if (a == ARM_RARM_INDEX)
        RS_Service(m->RS01);

    memcpy((void *)upper_state.board[a].gravity_tau_nm, state.tau_nm, sizeof(state.tau_nm));
    for (unsigned zero_joint = 0U; zero_joint < ARM_JOINT_COUNT; zero_joint++)
        Upper_ZeroCalibrationComplete(a, zero_joint);
}

void Upper_Service(uint32_t now)
{
    static bool previous_control_requested;
    static bool control_request_initialized;
    Upper_ApplyTrajectoryTimes();
    float dt = last_service_tick == 0U ? 0.002f : (now - last_service_tick) * 0.001f;
    unsigned a;
    if (dt <= 0.0f || dt > 0.02f)
        dt = 0.002f;
    last_service_tick = now;
    configure_motor_gains();
    Upper_ConfigureM2006Gains();
    for (a = 0U; a < 2U; a++)
        for (unsigned zero_joint = 0U; zero_joint < ARM_JOINT_COUNT; zero_joint++)
            Upper_ZeroCalibrationRequest(a, zero_joint);
    bool control_requested = arm_enable != 0U;
    if (!control_request_initialized || previous_control_requested != control_requested)
    {
        Upper_SyncArmEnableMode(control_requested);
        previous_control_requested = control_requested;
        control_request_initialized = true;
    }
    for (a = 0; a < 2U; ++a)
        Upper_ServiceArm(a, control_requested, dt, now);
    upper_larm_command_current = M2006_Calc(motors[ARM_LARM_INDEX].M2006, dt);
    upper_larm_command_tick = now;
}
