#include "final_task.h"
#include "../Communication/guangdian.h"
#include <math.h>
#include "arm_task.h"
#include "chassis_task.h"
#include "cup_task.h"
#include "status_task.h"
#include "../Driver/Verison/Camera.h"

send_to_final_t g_final_state;
volatile uint8_t pc3_low_mode;
volatile uint8_t final_pe0_hold;
volatile uint8_t final_pe1_hold;
volatile uint8_t final_pe5_trigger;

volatile uint8_t final_chassis_approach_active = 0U; /* 最终流程底盘接近动作状态 */
volatile uint8_t final_auto_control_lock = 0U; /* 最终流程自动控制锁定状态 */
volatile float g_camera_sky_target_offset_cm[2][3] = {
    {0.0f, 5.6f, 1.0f},
    {-2.5f, 2.65f, 1.0f}
}; /* 左右机械臂相机目标XYZ偏置，单位厘米 */

volatile float g_camera_sky_ik_timeout_ms = 2000.0f; /* 相机目标IK到达超时时间，单位毫秒 */
volatile float g_camera_sky_z_descent_cm = 5.0f; /* 相机目标下降距离，单位厘米 */
volatile float g_camera_sky_z_descent_speed_cm_s = 10.0f; /* 相机目标下降速度，单位厘米每秒 */
volatile float g_camera_sky_z_descent_wait_ms = 1000.0f; /* 相机目标下降等待时间，单位毫秒 */

volatile float Jarm_pose_pd15[2][ARM_JOINT_COUNT] = {{0.0f, 55.16f, 54.98f, 28.90f, 0.0f},
                                                    {0.0f, 38.31f, 44.62f, 20.97f, 0.0f}};
volatile float Jarm_pose_1[2][ARM_JOINT_COUNT] = {{0.0f, 40.00f, 10.00f, 0.00f, 0.0f},
                                                   {0.0f, 30.00f, 10.00f, 0.00f, 0.0f}};

volatile uint8_t active_key = AUTO_KEY_NONE; /* 当前自动流程按键 */

volatile pd10_1_stage_e pd10_1_stage = PD10_1_FIRST_PRESS; /* PD10 按键阶段 */
volatile pd11_1_stage_e pd11_1_stage = PD11_1_FIRST_PRESS; /* PD11_1 按键阶段 */

volatile pd11_flow_e pd11_flow = PD11_FLOW_IDLE; /* PD11 空闲流程 */
volatile pd12_flow_e pd12_flow = PD12_FLOW_IDLE; /* PD12 空闲流程 */
volatile pd13_flow_e pd13_flow = PD13_FLOW_IDLE; /* PD13 空闲流程 */
volatile pd14_flow_e pd14_flow = PD14_FLOW_IDLE; /* PD14 空闲流程 */
volatile pd15_flow_e pd15_flow = PD15_FLOW_IDLE; /* PD15 空闲流程 */
volatile pd10_1_flow_e pd10_1_flow = PD10_1_FLOW_IDLE;
static pa_l2_flow_e pa_l2_flow;
static uint8_t pa11_1_stage;
volatile pd11_1_flow_e pd11_1_flow = PD11_1_FLOW_IDLE; /* PD11 高电平模式流程 */

/* 同一时刻只有一个按键流程运行，双臂并行动作单独计时。 */
static uint32_t flow_deadline;
static uint32_t pd13_shoulder_tick;

volatile uint8_t final_auto_selected_arm = ARM_LARM_INDEX; /* 自动流程当前选中的机械臂编号 */
static uint32_t pd14_block_sequence;
static uint32_t pd14_block_accepted;
static float pd14_block_reference_xyz[3];
static bool pd14_block_reference_valid;
static bool pd14_block_stable_event;
static final_first_flow_e final_first_flow = FINAL_FIRST_FLOW_IDLE;

static final_sky_arm_t sky_arms[2];
volatile pa12_flow_e pa12_flow = PA12_FLOW_IDLE;
static bool pd10_slope_active; /* PD10 斜坡动作是否正在执行 */
static bool laser_stable_state; /* 经过滤波确认的激光稳定状态 */

static cup_prepare_e cup_prepare;
static bool block_pulse_active;

static pose_timer_t single_timer;
static pose_timer_t dual_timer;

static bool Final_ChassisStopped(void)
{
    return fabsf(common.chassis_ctrl.current_speed.vx) < 0.01f &&
           fabsf(common.chassis_ctrl.current_speed.vy) < 0.01f &&
           fabsf(common.chassis_ctrl.current_speed.vw) < 0.01f;
}

static void Final_SetBlockPulse(bool enabled)
{
    gpio_pd7 = 0U;
    gpio_pb6 = 0U;
    gpio_pb7 = enabled ? 1U : 0U;
    gpio_pd4 = enabled ? 1U : 0U;
    block_pulse_active = enabled;
}

static void Final_ResetAllAutoState(void)
{
    /* 先结束本流程启动的脉冲，再清除阶段标志。 */
    if (pd13_flow == PD13_FLOW_RIGHT_PULSE || pa12_flow == PA12_FLOW_VALVE_RIGHT || pd15_flow == PD15_FLOW_PREPARE2)
        gpio_pc10 = 0U;
    if (pd13_flow == PD13_FLOW_LEFT_PULSE || pa12_flow == PA12_FLOW_VALVE_LEFT)
        gpio_pd11 = 0U;
    if (block_pulse_active)
        Final_SetBlockPulse(false);
    final_pe0_hold = 0U;
    final_pe1_hold = 0U;
    for (uint8_t arm = ARM_LARM_INDEX; arm <= ARM_RARM_INDEX; ++arm)
    {
        if (final_first_flow != FINAL_FIRST_FLOW_IDLE)
            Arm_AutoExitIK(arm);
        if (final_first_flow != FINAL_FIRST_FLOW_IDLE || pa11_1_stage != 0U)
            Upper_SetArmIKTrajectoryBypass(arm, false);
        Upper_SetArmPD13ReturnTrajectory(arm, false);
    }
    single_timer.running = false;
    dual_timer.running = false;
    cup_prepare = CUP_PREP_IDLE;
    pa_l2_flow = PA_L2_FLOW_IDLE;
    pa11_1_stage = 0U;
    pa12_flow = PA12_FLOW_IDLE;
    pd14_block_stable_event = false;
    pd14_block_reference_valid = false;
    final_first_flow = FINAL_FIRST_FLOW_IDLE;
    path_name = PATH_STATE_NO;
    final_chassis_approach_active = 0U;
    pd10_1_stage = PD10_1_FIRST_PRESS;
    pd11_1_stage = PD11_1_FIRST_PRESS;
    pd13_flow = PD13_FLOW_IDLE;
    pd14_flow = PD14_FLOW_IDLE;
    pd11_flow = PD11_FLOW_IDLE;
    pd11_1_flow = PD11_1_FLOW_IDLE;
    pd10_1_flow = PD10_1_FLOW_IDLE;
    pd12_flow = PD12_FLOW_IDLE;
    pd15_flow = PD15_FLOW_IDLE;
    final_auto_selected_arm = ARM_LARM_INDEX;
    active_key = AUTO_KEY_NONE;
    pd10_slope_active = false;
}

static bool Final_ArmPoseWithinTolerance(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT], uint8_t last_joint)
{
    if (arm >= 2U || pose == NULL || last_joint >= ARM_JOINT_COUNT)
        return false;

    for (uint8_t joint = ARM_JOINT_ROOT; joint <= last_joint; ++joint)
    {
        const float error = arm_feedback_angle[arm][joint] - pose[joint];
        if (!isfinite(error) || fabsf(error) > ARM_REACH_TOLERANCE_DEG)
            return false;
    }
    return true;
}

static bool Final_PoseReachedOrTimedOut(pose_timer_t *timer, bool reached,
                                        const volatile float *left, const volatile float *right,
                                        uint32_t timeout_ms)
{
    if (reached)
    {
        timer->running = false;
        return true;
    }
    const uint32_t now = HAL_GetTick();
    if (!timer->running || timer->left != left || timer->right != right)
    {
        timer->left = left;
        timer->right = right;
        timer->start_tick = now;
        timer->running = true;
    }
    if (now - timer->start_tick < timeout_ms)
        return false;
    timer->running = false;
    return true;
}

static bool Final_SingleArmPoseReached(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT])
{
    if (arm >= 2U || pose == NULL)
        return false;
    return Final_PoseReachedOrTimedOut(&single_timer, Final_ArmPoseWithinTolerance(arm, pose, ARM_JOINT_ELBOW),
                                       arm == ARM_LARM_INDEX ? pose : NULL, arm == ARM_RARM_INDEX ? pose : NULL, 1000U);
}

static bool Final_DualArmPoseReached(const volatile float *left, const volatile float *right)
{
    const bool reached = Final_ArmPoseWithinTolerance(ARM_LARM_INDEX, left, ARM_JOINT_ELBOW) &&
                         Final_ArmPoseWithinTolerance(ARM_RARM_INDEX, right, ARM_JOINT_ELBOW);
    return Final_PoseReachedOrTimedOut(&dual_timer, reached, left, right, 1000U);
}

static bool Final_ArmIKTargetReached(uint8_t arm)
{
    for (uint8_t joint = ARM_JOINT_ROOT; joint < ARM_JOINT_COUNT; ++joint)
    {
        float error = arm_feedback_angle[arm][joint] - arm_target[arm][joint];
        if (!isfinite(error))
            return false;
        if (joint == ARM_JOINT_ROTATION && fabsf(error) > 180.0f)
            error = remainderf(error, 360.0f);
        if (fabsf(error) > 1.0f)
            return false;
    }
    return true;
}

/* 首段只由当前按键推进，完成后由调用者选择各自的下一阶段。 */
static bool Final_PrepareCup(bool held, bool reset_upper, uint32_t delay_ms)
{
    switch (cup_prepare)
    {
    case CUP_PREP_IDLE:
        if (held)
        {
            if (reset_upper)
                suction_target[ucup][2U] = 0.0f;
<<<<<<< HEAD
                suction_target[dcup][2U] = 0.0f;
                *next_flow = 1U;
            }
            break;
        case 1U:
            if (path_name == PATH_STATE_NO)
            {
                Cup_ResetAction();
                Cup_SetTarget(105.0f, 545.0f, 98.0f, 96.0f);
                gpio_pd7 = 1U; gpio_pb6 = 1U; gpio_pb7 = 0U; gpio_pd4 = 0U; gpio_pd3 = 0U;
                *next_flow = 2U;
            }
            break;
        case 2U:
            if (Cup_Reached(105.0f, 545.0f, 98.0f, 96.0f))
            {
                stp23l_state = 0U;
                *next_flow = 3U;
            }
            break;
        case 3U:
            if (fabsf(common.chassis_ctrl.current_yaw - 1.57f) <= 0.05f)
            {
                path_name = DUI_KUAI_DADI;
                *next_flow = 4U;
            }
            break;
        case 4U:
            if (pressed)
            {
                gpio_pd3 = 1U;
                *deadline = HAL_GetTick() + 200U;
                *next_flow = 5U;
            }
            break;
        case 5U:
            if ((int32_t)(HAL_GetTick() - *deadline) >= 0)
            {
                suction_target[ucup][2U] = 78.0f;
                *deadline = HAL_GetTick() + 500U;
                *next_flow = 6U;
            }
            break;
        case 6U:
            if ((int32_t)(HAL_GetTick() - *deadline) >= 0)
            {
                suction_target[dcup][2U] = 600.0f;
                *next_flow = 7U;
                *completed = true;
                return;
            }
            break;
        default:
            break;
=======
            suction_target[dcup][2U] = 0.0f;
            cup_prepare = CUP_PREP_WAIT_PATH;
        }
        break;
    case CUP_PREP_WAIT_PATH:
        if (path_name == PATH_STATE_NO)
        {
            Cup_ResetAction();
            Cup_SetTarget(105.0f, 545.0f, 98.0f, 96.0f);
            gpio_pd7 = 1U;
            gpio_pb6 = 1U;
            gpio_pb7 = 0U;
            gpio_pd4 = 0U;
            gpio_pd3 = 0U;
            cup_prepare = CUP_PREP_WAIT_POSE;
        }
        break;
    case CUP_PREP_WAIT_POSE:
        if (Cup_Reached(105.0f, 545.0f, 98.0f, 96.0f))
        {
            stp23l_state = 0U;
            cup_prepare = CUP_PREP_WAIT_YAW;
        }
        break;
    case CUP_PREP_WAIT_YAW:
        if (fabsf(common.current_yaw - 1.57f) <= 0.05f)
        {
            path_name = DUI_KUAI_DADI;
            cup_prepare = CUP_PREP_WAIT_PRESS;
        }
        break;
    case CUP_PREP_WAIT_PRESS:
        if (held)
        {
            gpio_pd3 = 1U;
            flow_deadline = HAL_GetTick() + delay_ms;
            cup_prepare = CUP_PREP_WAIT_UPPER;
        }
        break;
    case CUP_PREP_WAIT_UPPER:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            suction_target[ucup][2U] = 78.0f;
            flow_deadline = HAL_GetTick() + 500U;
            cup_prepare = CUP_PREP_WAIT_LOWER;
        }
        break;
    case CUP_PREP_WAIT_LOWER:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            suction_target[dcup][2U] = 600.0f;
            cup_prepare = CUP_PREP_IDLE;
            return true;
        }
        break;
    }
    return false;
}

static void Final_ProcessArmReturn(uint8_t arm)
{
    final_sky_arm_t *state = &sky_arms[arm];
    if (state->stage != SKY_RETURN_SHOULDER && state->stage != SKY_RETURN_JOINTS)
    {
        Arm_AutoExitIK(arm);
        Upper_SetArmPD13ReturnTrajectory(arm, true);
        Upper_SetArmIKTrajectoryBypass(arm, false);
        Arm_ApplySingleShoulderPose(arm, arm_pose_pd14[arm]);
        state->deadline = HAL_GetTick() + 200U;
        state->stage = SKY_RETURN_SHOULDER;
    }
    else if (state->stage == SKY_RETURN_SHOULDER &&
             (int32_t)(HAL_GetTick() - state->deadline) >= 0)
    {
        Arm_ApplySinglePoseExceptShoulder(arm, arm_pose_pd14[arm]);
        state->deadline = HAL_GetTick() + 200U;
        state->stage = SKY_RETURN_JOINTS;
    }
    else if (state->stage == SKY_RETURN_JOINTS &&
             (int32_t)(HAL_GetTick() - state->deadline) >= 0)
    {
        /* 各电机已保存回收轨迹时长，后续目标恢复普通规划。 */
        Upper_SetArmPD13ReturnTrajectory(arm, false);
        if (state->yaw_deg > 270.0f)
            (void)Arm_ApplyJointTargetDegrees(arm, ARM_JOINT_ROTATION,
                                              360.0f - state->yaw_deg);
        state->stage = SKY_DONE;
>>>>>>> 80c2513b4878872375724e909fc6eebc75f6a2d3
    }
}

static void Final_ProcessFirstFlow(void)
{
    switch (final_first_flow)
    {
    case FINAL_FIRST_FLOW_START:
        for (uint8_t arm = ARM_LARM_INDEX; arm <= ARM_RARM_INDEX; ++arm)
        {
            Arm_AutoExitIK(arm);
            Upper_SetArmIKTrajectoryBypass(arm, true);
        }
        Arm_SetDualPose(Jarm_pose_1, false);
        final_first_flow = FINAL_FIRST_FLOW_PATH1;
        break;
    case FINAL_FIRST_FLOW_PATH1:
        if (Final_DualArmPoseReached(Jarm_pose_1[ARM_LARM_INDEX],
                                     Jarm_pose_1[ARM_RARM_INDEX]))
        {
            flow_deadline = HAL_GetTick() + FINAL_SKY_VI_MS;
            final_first_flow = FINAL_FIRST_FLOW_PREPARE1;
        }
        break;
    case FINAL_FIRST_FLOW_PREPARE1:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            for (uint8_t arm = ARM_LARM_INDEX; arm <= ARM_RARM_INDEX; ++arm)
            {
                sky_arms[arm] = (final_sky_arm_t){
                    .rx_ms = g_camera_sky[arm].last_rx_ms,
                    .sequence = g_camera_sky[arm].sequence,
                    .deadline = HAL_GetTick() + 1000U,
                    .stage = SKY_WAIT_FRAME
                };
            }
            gpio_pc11 = 1U;
            gpio_pd0 = 1U;
            final_first_flow = FINAL_FIRST_FLOW_WAIT_SECOND;
        }
        break;
    case FINAL_FIRST_FLOW_WAIT_SECOND:
    {
        bool both_finished = true;
        for (uint8_t arm = ARM_LARM_INDEX; arm <= ARM_RARM_INDEX; ++arm)
        {
            final_sky_arm_t *state = &sky_arms[arm];
            if (state->stage == SKY_DONE)
                continue;
            both_finished = false;
            if (state->stage == SKY_RETURN_SHOULDER || state->stage == SKY_RETURN_JOINTS)
            {
                Final_ProcessArmReturn(arm);
                continue;
            }
            if (state->stage == SKY_WAIT_FRAME || state->stage == SKY_ROTATE)
            {
                /* 通过检查后锁定坐标和角度，旋转期间不再读取新帧。 */
                if (state->stage == SKY_WAIT_FRAME)
                {
                    const bool camera_updated =
                        g_camera_sky[arm].sequence != state->sequence ||
                        g_camera_sky[arm].last_rx_ms != state->rx_ms;
                    if (!camera_updated &&
                        (int32_t)(HAL_GetTick() - state->deadline) >= 0)
                    {
                        /* 相机断流时跳过该臂，只有 PA12 需要立即收臂。 */
                        if (active_key == AUTO_KEY_PA12)
                        {
                            Upper_SetArmIKTrajectoryBypass(arm, false);
                            Arm_SetSinglePose(arm, arm_pose_pd14[arm], true);
                        }
                        state->stage = SKY_DONE;
                        continue;
                    }
                    if (camera_updated)
                    {
                        const bool camera_coordinates_valid = g_camera_sky[arm].valid != 0U &&
                                                              isfinite(g_camera_sky[arm].x_m) &&
                                                              isfinite(g_camera_sky[arm].y_m) &&
                                                              isfinite(g_camera_sky[arm].z_m) &&
                                                              isfinite(g_camera_sky[arm].yaw_deg);
                        const uint32_t now = HAL_GetTick();
                        bool coordinate_jump_too_large = false;

                        state->rx_ms = g_camera_sky[arm].last_rx_ms;
                        state->sequence = g_camera_sky[arm].sequence;
                        state->deadline = now + 1000U;
                        if (!camera_coordinates_valid)
                        {
                            state->stable_valid = false;
                            state->start_tick = 0U;
                        }
                        else
                        {
                            if (state->stable_valid)
                            {
                                coordinate_jump_too_large =
                                    fabsf(g_camera_sky[arm].x_m - state->stable_xyz[0]) > 1.0f ||
                                    fabsf(g_camera_sky[arm].y_m - state->stable_xyz[1]) > 1.0f ||
                                    fabsf(g_camera_sky[arm].z_m - state->stable_xyz[2]) > 1.0f;
                            }
                            state->stable_xyz[0] = g_camera_sky[arm].x_m;
                            state->stable_xyz[1] = g_camera_sky[arm].y_m;
                            state->stable_xyz[2] = g_camera_sky[arm].z_m;
                            if (!state->stable_valid || coordinate_jump_too_large)
                            {
                                state->stable_valid = true;
                                state->start_tick = now;
                            }
                            else if ((uint32_t)(now - state->start_tick) >= 500U)
                            {
                                state->target[0] = g_camera_sky[arm].x_m + g_camera_sky_target_offset_cm[arm][0];
                                state->target[1] = g_camera_sky[arm].y_m + g_camera_sky_target_offset_cm[arm][1];
                                state->target[2] = g_camera_sky[arm].z_m + g_camera_sky_target_offset_cm[arm][2];
                                state->yaw_deg = g_camera_sky[arm].yaw_deg;
                                if (state->yaw_deg < 0.0f)
                                    state->yaw_deg = 0.0f;
                                else if (state->yaw_deg > 360.0f)
                                    state->yaw_deg = 360.0f;
                                state->stage = SKY_ROTATE;
                            }
                        }
                    }
                }
                if (state->stage != SKY_ROTATE)
                    continue;
                if (!Final_ChassisStopped() ||
                    !Upper_IsArmIKTargetReachable(arm, state->target))
                {
                    state->stage = SKY_WAIT_FRAME;
                    continue;
                }
                {
                    const float rotation_target = state->yaw_deg > 270.0f ?
                                                      0.0f : state->yaw_deg;
                    (void)Arm_ApplyJointTargetDegrees(arm, ARM_JOINT_ROTATION, rotation_target);
                    const float rotation_feedback = arm_feedback_angle[arm][ARM_JOINT_ROTATION];
                    if (!isfinite(rotation_feedback) || fabsf(rotation_feedback - rotation_target) > ARM_REACH_TOLERANCE_DEG)
                        continue;
                    if (!isfinite(rotation_target + arm_feedback_angle[arm][ARM_JOINT_ROOT]) ||
                        !Arm_AutoEnterIK(arm, state->target))
                        continue;
                    float ik_timeout_ms = g_camera_sky_ik_timeout_ms;
                    if (!isfinite(ik_timeout_ms) || ik_timeout_ms <= 0.0f)
                        ik_timeout_ms = 2000.0f;
                    state->stage = SKY_WAIT_IK;
                    state->deadline = HAL_GetTick() + (uint32_t)ik_timeout_ms;
                }
            }
            if (state->stage == SKY_WAIT_IK)
            {
                if (arm_debug_ik_target_valid[arm] == 0U ||
                    arm_debug_target_source[arm] != 2U)
                {
                    /* 逆解始终未生效时按超时收臂，禁止进入下降阶段。 */
                    if ((int32_t)(HAL_GetTick() - state->deadline) >= 0)
                        Final_ProcessArmReturn(arm);
                    continue;
                }
                state->stage = SKY_APPROACH;
                continue;
            }
            if (state->stage == SKY_APPROACH)
            {
                const bool reached = Final_ArmIKTargetReached(arm);
                if (!reached && (int32_t)(HAL_GetTick() - state->deadline) < 0)
                    continue;
                if (reached)
                {
                    uint32_t descent_wait_ms;
                    descent_wait_ms = (uint32_t)((isfinite(g_camera_sky_z_descent_wait_ms) &&
                                                 g_camera_sky_z_descent_wait_ms > 0.0f) ?
                                                g_camera_sky_z_descent_wait_ms : 500.0f);
                    if (descent_wait_ms == 0U)
                        descent_wait_ms = 1U;
                    Upper_SetArmIKTrajectoryBypass(arm, true);
                    Upper_SetArmIKFixedTarget(arm, false);
                    state->start_tick = HAL_GetTick();
                    state->deadline = state->start_tick + descent_wait_ms;
                    state->stage = SKY_DESCEND;
                    continue;
                }
            }
            else if (state->stage == SKY_DESCEND)
            {
                uint32_t elapsed_ms = HAL_GetTick() - state->start_tick;
                float descent_speed = g_camera_sky_z_descent_speed_cm_s;
                float descent_distance = g_camera_sky_z_descent_cm;
                float descent_cm;
                if (!isfinite(descent_speed) || descent_speed <= 0.0f)
                    descent_speed = 1.0f;
                if (!isfinite(descent_distance) || descent_distance <= 0.0f)
                    descent_distance = 1.0f;
                descent_cm = fminf(descent_distance, (float)elapsed_ms * 0.001f * descent_speed);
                float descent_z = state->target[2] - descent_cm;
                Upper_SetArmIKTarget(arm, state->target[0],
                                     state->target[1], descent_z);
                if (descent_cm < descent_distance &&
                    (int32_t)(HAL_GetTick() - state->deadline) < 0)
                    continue;
            }
            Final_ProcessArmReturn(arm);
        }
        if (both_finished)
        {
            flow_deadline = HAL_GetTick() + 1000U;
            final_first_flow = FINAL_FIRST_FLOW_PD14_CHECK;
        }
        break;
    }
    case FINAL_FIRST_FLOW_PD14_CHECK:
        /* 两臂均到位或等待超时后结束首段，旋转轴按实际下发角度判断。 */
        if ((int32_t)(HAL_GetTick() - flow_deadline) < 0)
        {
            for (uint8_t arm = ARM_LARM_INDEX; arm <= ARM_RARM_INDEX; ++arm)
            {
                const float rotation_error = arm_feedback_angle[arm][ARM_JOINT_ROTATION] -
                                             arm_target[arm][ARM_JOINT_ROTATION];
                if (!Final_ArmPoseWithinTolerance(arm, arm_pose_pd14[arm], ARM_JOINT_WRIST) ||
                    !isfinite(rotation_error) || fabsf(rotation_error) > ARM_REACH_TOLERANCE_DEG)
                    return;
            }
        }
        final_first_flow = FINAL_FIRST_FLOW_IDLE;
        break;
    default:
        break;
    }
}

static void Final_ProcessPD10(bool held)
{
    if (!pd10_slope_active)
    {
        if (held)
        {
            path_name = GO_TO_SLOPE;
            pd10_slope_active = true;
        }
        return;
    }

    if (g_final_state.is_path_finish == GO_TO_SLOPE)
    {
        pd10_slope_active = false;
        active_key = AUTO_KEY_NONE;
    }
}

static void Final_ProcessPD11(bool held)
{
    if (pd11_flow == PD11_FLOW_IDLE)
    {
        if (Final_PrepareCup(held || pd14_block_stable_event, false, 300U))
        {
<<<<<<< HEAD
        case PD11_FLOW_IDLE:
            if (pd11_pressed || pd14_block_stable_event)
            {
                pd14_block_stable_event = false;
                suction_target[dcup][2U] = 0.0f;
                pd11_flow = PD11_FLOW_PATH1;
            }
            break;
        case PD11_FLOW_PATH1:
            if (path_name == PATH_STATE_NO)
            {
                Cup_ResetAction();
                Cup_SetTarget(105.0f, 545.0f, 98.0f, 96.0f);
                gpio_pd7 = 1U; gpio_pb6 = 1U; gpio_pb7 = 0U; gpio_pd4 = 0U; gpio_pd3 = 0U;
                pd11_flow = PD11_FLOW_PREPARE1;
            }
            break;
        case PD11_FLOW_PREPARE1:
            if (Cup_Reached(105.0f, 545.0f, 98.0f, 96.0f))
            {
                stp23l_state = 0U;
                pd11_flow = PD11_FLOW_CATCH1;
            }
            break;
        case PD11_FLOW_CATCH1:
            if (fabsf(common.chassis_ctrl.current_yaw - 1.57f) <= 0.05f)
            {
                path_name = DUI_KUAI_DADI;
                pd11_flow = PD11_FLOW_WAIT_SECOND;
            }
            break;
        case PD11_FLOW_WAIT_SECOND:
            if (pd11_pressed)
            {
                gpio_pd3 = 1U;
                pd11_wait_deadline = HAL_GetTick() + 300U;
                pd11_flow = PD11_FLOW_WAIT_SECOND2;
            }
            break;
        case PD11_FLOW_WAIT_SECOND2:
            if ((int32_t)(HAL_GetTick() - pd11_wait_deadline) >= 0)
            {
                pd11_wait_deadline = HAL_GetTick() + 500U;
                suction_target[ucup][2U] = 78.0f;
                pd11_flow = PD11_FLOW_WAIT_SECOND3;
            }
            break;
        case PD11_FLOW_WAIT_SECOND3:
            if ((int32_t)(HAL_GetTick() - pd11_wait_deadline) >= 0)
            {
                pd11_stage = PD11_SECOND_PRESS;
                suction_target[dcup][2U] = 600.0f;
                pd11_flow = PD11_FLOW_MOTOR1;
            }
            break;
        default:
            break;
=======
            pd11_flow = PD11_FLOW_MOTOR1;
        }
        pd14_block_stable_event = false;
        return;
    }
    switch (pd11_flow)
    {
    case PD11_FLOW_MOTOR1:
        if (Cup_M3508Reached(590.0f, 610.0f))
        {
            Cup_SetTarget(10.0f, 830.0f, 98.0f, 6.0f);
            pd11_flow = PD11_FLOW_WAIT_SECOND_CUP;
>>>>>>> 80c2513b4878872375724e909fc6eebc75f6a2d3
        }
        break;
    case PD11_FLOW_WAIT_SECOND_CUP:
        if (Cup_Reached(10.0f, 830.0f, 98.0f, 6.0f))
        {
<<<<<<< HEAD
        case PD11_FLOW_MOTOR1:
            if (Cup_M3508Reached(590.0f, 610.0f))
            {
                Cup_SetTarget(10.0f, 830.0f, 98.0f, 6.0f);
                pd11_flow = PD11_FLOW_WAIT_SECOND_CUP;
            }
            break;
        case PD11_FLOW_WAIT_SECOND_CUP:
            if (Cup_Reached(10.0f, 830.0f, 98.0f, 6.0f))
            {
                path_name = L1_Public_Di;
                pd11_flow = PD11_FLOW_PATH2;
            } 
            break;
        case PD11_FLOW_PATH2:
            if (g_final_state.is_path_finish == L1_Public_Di)
            {
                suction_target[dcup][2U] = 0.0f;
                pd11_flow = PD11_FLOW_CATCH2;
            }
            break;
        case PD11_FLOW_CATCH2:
            if (Cup_M3508Reached(0.0f, 10.0f))
            {
                Cup_SetTarget(260.0f, 830.0f, 8.0f, 6.0f);
                pd11_flow = PD11_FLOW_CATCH3;
            }
            break;
        case PD11_FLOW_CATCH3:
            if (Cup_Reached(260.0f, 830.0f, 8.0f, 6.0f))
            {
                suction_target[ucup][2U] = 0.0f;
                pd11_flow = PD11_FLOW_CATCH4;
            }
            break;
        case PD11_FLOW_CATCH4:
            if (Cup_J4310Reached(0.0f))
            {
                pd11_wait_deadline = HAL_GetTick() + 500U;
                pd11_flow = PD11_FLOW_CATCH5;
            }
            break;
        case PD11_FLOW_CATCH5:
            if ((int32_t)(HAL_GetTick() - pd11_wait_deadline) >= 0)
            {
                gpio_pd3 = 0U;
                pd11_wait_deadline = HAL_GetTick() + 500U;
                pd11_flow = PD11_FLOW_MOTOR2;
            }
            break;
        case PD11_FLOW_MOTOR2:
            if ((int32_t)(HAL_GetTick() - pd11_wait_deadline) >= 0)
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 1U; gpio_pd4 = 1U;
                pd11_wait_deadline = HAL_GetTick() + FINAL_BLOCK_PULSE_MS;
                pd11_flow = PD11_FLOW_HOLD2;
            }
            break;
        case PD11_FLOW_HOLD2:
            if ((int32_t)(HAL_GetTick() - pd11_wait_deadline) >= 0)
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 0U; gpio_pd4 = 0U;
                Cup_SetTarget(10.0f, 125.0f, 8.0f, 6.0f);
                pd11_wait_deadline = HAL_GetTick() + 1000U;
                path_name = Public_Back;
                pd11_flow = PD11_FLOW_RETURN;
            }
            break;
        case PD11_FLOW_RETURN:
            if ((int32_t)(HAL_GetTick() - pd11_wait_deadline) >= 0)
            {
                Cup_SetTarget(10.0f, 125.0f, 98.0f, 96.0f);
                pd11_stage = PD11_FIRST_PRESS;
                pd11_flow = PD11_FLOW_IDLE;
                active_key = AUTO_KEY_NONE;
            }
            break;
        default:
            break;
=======
            path_name = TO_NEAR_L1_PUBLIC_BIG_BLOCK;
            pd11_flow = PD11_FLOW_PATH2;
        }
        break;
    case PD11_FLOW_PATH2:
        if (g_final_state.is_path_finish == TO_NEAR_L1_PUBLIC_BIG_BLOCK)
        {
            suction_target[dcup][2U] = 0.0f;
            pd11_flow = PD11_FLOW_CATCH2;
        }
        break;
    case PD11_FLOW_CATCH2:
        if (Cup_M3508Reached(0.0f, 10.0f))
        {
            Cup_SetTarget(260.0f, 830.0f, 8.0f, 6.0f);
            pd11_flow = PD11_FLOW_CATCH3;
        }
        break;
    case PD11_FLOW_CATCH3:
        if (Cup_Reached(260.0f, 830.0f, 8.0f, 6.0f))
        {
            suction_target[ucup][2U] = 0.0f;
            pd11_flow = PD11_FLOW_CATCH4;
        }
        break;
    case PD11_FLOW_CATCH4:
        if (Cup_J4310Reached(0.0f))
        {
            flow_deadline = HAL_GetTick() + 500U;
            pd11_flow = PD11_FLOW_CATCH5;
        }
        break;
    case PD11_FLOW_CATCH5:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            gpio_pd3 = 0U;
            flow_deadline = HAL_GetTick() + 500U;
            pd11_flow = PD11_FLOW_MOTOR2;
        }
        break;
    case PD11_FLOW_MOTOR2:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Final_SetBlockPulse(true);
            flow_deadline = HAL_GetTick() + FINAL_BLOCK_PULSE_MS;
            pd11_flow = PD11_FLOW_HOLD2;
        }
        break;
    case PD11_FLOW_HOLD2:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Final_SetBlockPulse(false);
            Cup_SetTarget(10.0f, 125.0f, 8.0f, 6.0f);
            flow_deadline = HAL_GetTick() + 1000U;
            path_name = BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF;
            pd11_flow = PD11_FLOW_RETURN;
        }
        break;
    case PD11_FLOW_RETURN:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Cup_SetTarget(10.0f, 125.0f, 98.0f, 96.0f);
            pd11_flow = PD11_FLOW_IDLE;
            active_key = AUTO_KEY_NONE;
>>>>>>> 80c2513b4878872375724e909fc6eebc75f6a2d3
        }
        break;
    default:
        break;
    }
}

static void Final_ProcessPD12(bool held)
{
    if (pd12_flow == PD12_FLOW_IDLE)
    {
        if (Final_PrepareCup(held, false, 200U))
        {
<<<<<<< HEAD
        case PD12_FLOW_IDLE:
            if (pd12_pressed)
            {
                suction_target[dcup][2U] = 0.0f;
                pd12_flow = PD12_FLOW_PATH1;
            }
            break;
        case PD12_FLOW_PATH1:
            if (path_name == PATH_STATE_NO)
            {
                Cup_ResetAction();
                Cup_SetTarget(105.0f, 545.0f, 98.0f, 96.0f);
                gpio_pd7 = 1U; gpio_pb6 = 1U; gpio_pb7 = 0U; gpio_pd4 = 0U; gpio_pd3 = 0U;
                pd12_flow = PD12_FLOW_PREPARE1;
            }
            break;
        case PD12_FLOW_PREPARE1:
            if (Cup_Reached(105.0f, 545.0f, 98.0f, 96.0f))
            {
                stp23l_state = 0U;
                pd12_flow = PD12_FLOW_CATCH1;
            }
            break;
        case PD12_FLOW_CATCH1:
            if (fabsf(common.chassis_ctrl.current_yaw - 1.57f) <= 0.05f)
            {
                path_name = DUI_KUAI_DADI;
                pd12_flow = PD12_FLOW_WAIT_SECOND;
            }
            break;
        case PD12_FLOW_WAIT_SECOND:
            if (pd12_pressed)
            {
                gpio_pd3 = 1U;
                pd12_wait_deadline = HAL_GetTick() + 200U;
                pd12_flow = PD12_FLOW_WAIT_SECOND2;
            }
            break;
        case PD12_FLOW_WAIT_SECOND2:
            if ((int32_t)(HAL_GetTick() - pd12_wait_deadline) >= 0)
            {
                pd12_wait_deadline = HAL_GetTick() + 500U;
                suction_target[ucup][2U] = 78.0f;
                pd12_flow = PD12_FLOW_WAIT_SECOND3;
            }
            break;
        case PD12_FLOW_WAIT_SECOND3:
            if ((int32_t)(HAL_GetTick() - pd12_wait_deadline) >= 0)
            {
                pd12_stage = PD12_SECOND_PRESS;
                suction_target[dcup][2U] = 600.0f;
                pd12_flow = PD12_FLOW_MOTOR1;
            }
            break;
        default:
            break;
=======
            pd12_flow = PD12_FLOW_MOTOR1;
        }
        return;
    }
    switch (pd12_flow)
    {
    case PD12_FLOW_MOTOR1:
        if (Cup_M3508Reached(590.0f, 610.0f))
        {
            Cup_SetTarget(10.0f, 820.0f, 98.0f, 186.0f);
            pd12_flow = PD12_FLOW_WAIT_SECOND_CUP;
>>>>>>> 80c2513b4878872375724e909fc6eebc75f6a2d3
        }
        break;
    case PD12_FLOW_WAIT_SECOND_CUP:
        if (Cup_Reached(10.0f, 820.0f, 98.0f, 186.0f))
        {
<<<<<<< HEAD
        case PD12_FLOW_MOTOR1:
            if (Cup_M3508Reached(590.0f, 610.0f))
            {
                Cup_SetTarget(10.0f, 820.0f, 98.0f, 186.0f);
                pd12_flow = PD12_FLOW_WAIT_SECOND_CUP;
            }
            break;
        case PD12_FLOW_WAIT_SECOND_CUP:
            if (Cup_Reached(10.0f, 820.0f, 98.0f, 186.0f))
            {
                path_name = L1_Private_Di;
                pd12_flow = PD12_FLOW_PATH2;
            }
            break;
        case PD12_FLOW_PATH2:
            if (g_final_state.is_path_finish == L1_Private_Di)
            {
                suction_target[dcup][2U] = 0.0f;
                pd12_flow = PD12_FLOW_CATCH2;
            }
            break;
        case PD12_FLOW_CATCH2:
            if (Cup_M3508Reached(0.0f, 10.0f))
            {
                Cup_SetTarget(340.0f, 820.0f, 188.0f, 186.0f);
                pd12_flow = PD12_FLOW_CATCH3;
            }
            break;
        case PD12_FLOW_CATCH3:
            if (Cup_Reached(340.0f, 820.0f, 188.0f, 186.0f))
            {
                suction_target[ucup][2U] = 0.0f;
                pd12_flow = PD12_FLOW_CATCH4;
            }
            break;
        case PD12_FLOW_CATCH4:
            if (Cup_J4310Reached(0.0f))
            {
                gpio_pd3 = 0U;
                pd12_wait_deadline = HAL_GetTick() + 500U;
                pd12_flow = PD12_FLOW_MOTOR2;
            }
            break;
        case PD12_FLOW_MOTOR2:
            if ((int32_t)(HAL_GetTick() - pd12_wait_deadline) >= 0)
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 1U; gpio_pd4 = 1U;
                pd12_wait_deadline = HAL_GetTick() + FINAL_BLOCK_PULSE_MS;
                pd12_flow = PD12_FLOW_HOLD2;
            }
            break;
        case PD12_FLOW_HOLD2:
            if ((int32_t)(HAL_GetTick() - pd12_wait_deadline) >= 0)
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 0U; gpio_pd4 = 0U;
                Cup_SetTarget(10.0f, 370.0f, 188.0f, 186.0f);
                suction_target[dcup][2U] = 78.0f;
                path_name = Private_Back;
                pd12_flow = PD12_FLOW_RETURN;
            }
            break;
        case PD12_FLOW_RETURN:
            if (g_final_state.is_path_finish == Private_Back)
            {
                Cup_SetTarget(10.0f, 370.0f, 98.0f, 96.0f);
                pd12_wait_deadline = HAL_GetTick() + 1000U;
                suction_target[ucup][2U] = 78.0f;
                pd12_flow = PD12_FLOW_RETURN2;
            }
        case PD12_FLOW_RETURN2:
            if ((int32_t)(HAL_GetTick() - pd12_wait_deadline) >= 0)
            {
                Cup_SetTarget(10.0f, 45.0f, 98.0f, 96.0f);
                pd12_stage = PD12_FIRST_PRESS;
                pd12_flow = PD12_FLOW_IDLE;
                active_key = AUTO_KEY_NONE;
            }
            break;
        default:
            break;
=======
            path_name = TO_NEAR_L1_PRIVATE_BIG_BLOCK;
            pd12_flow = PD12_FLOW_PATH2;
>>>>>>> 80c2513b4878872375724e909fc6eebc75f6a2d3
        }
        break;
    case PD12_FLOW_PATH2:
        if (g_final_state.is_path_finish == TO_NEAR_L1_PRIVATE_BIG_BLOCK)
        {
            suction_target[dcup][2U] = 0.0f;
            pd12_flow = PD12_FLOW_CATCH2;
        }
        break;
    case PD12_FLOW_CATCH2:
        if (Cup_M3508Reached(0.0f, 10.0f))
        {
            Cup_SetTarget(340.0f, 820.0f, 188.0f, 186.0f);
            pd12_flow = PD12_FLOW_CATCH3;
        }
        break;
    case PD12_FLOW_CATCH3:
        if (Cup_Reached(340.0f, 820.0f, 188.0f, 186.0f))
        {
            suction_target[ucup][2U] = 0.0f;
            pd12_flow = PD12_FLOW_CATCH4;
        }
        break;
    case PD12_FLOW_CATCH4:
        if (Cup_J4310Reached(0.0f))
        {
            gpio_pd3 = 0U;
            flow_deadline = HAL_GetTick() + 500U;
            pd12_flow = PD12_FLOW_MOTOR2;
        }
        break;
    case PD12_FLOW_MOTOR2:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Final_SetBlockPulse(true);
            flow_deadline = HAL_GetTick() + FINAL_BLOCK_PULSE_MS;
            pd12_flow = PD12_FLOW_HOLD2;
        }
        break;
    case PD12_FLOW_HOLD2:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Final_SetBlockPulse(false);
            Cup_SetTarget(10.0f, 370.0f, 188.0f, 186.0f);
            suction_target[dcup][2U] = 78.0f;
            path_name = BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF;
            pd12_flow = PD12_FLOW_RETURN;
        }
        break;
    case PD12_FLOW_RETURN:
        if (g_final_state.is_path_finish == BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF)
        {
            Cup_SetTarget(10.0f, 370.0f, 98.0f, 96.0f);
            flow_deadline = HAL_GetTick() + 1000U;
            suction_target[ucup][2U] = 78.0f;
            pd12_flow = PD12_FLOW_RETURN2;
        }
    case PD12_FLOW_RETURN2:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Cup_SetTarget(10.0f, 45.0f, 98.0f, 96.0f);
            pd12_flow = PD12_FLOW_IDLE;
            active_key = AUTO_KEY_NONE;
        }
        break;
    default:
        break;
    }
}

static void Final_ProcessPD13(bool held)
{
    if (final_first_flow != FINAL_FIRST_FLOW_IDLE)
    {
        Final_ProcessFirstFlow();
        if (final_first_flow == FINAL_FIRST_FLOW_IDLE)
        {
            pd13_flow = PD13_FLOW_PREPARE;
        }
        return;
    }
    switch (pd13_flow)
    {
    case PD13_FLOW_IDLE:
        if (held)
            pd13_flow = PD13_FLOW_PREPARE;
        break;
    case PD13_FLOW_PREPARE:
        Arm_SetDualPose(final_pd13_zero_pose, false);
        if (Final_DualArmPoseReached(final_pd13_zero_pose[ARM_LARM_INDEX], final_pd13_zero_pose[ARM_RARM_INDEX]))
        {
            path_name = L1_Private_Sky;
            pd13_flow = PD13_FLOW_PATH;
        }
        break;
    case PD13_FLOW_PATH:
        if (g_final_state.is_path_finish == L1_Private_Sky)
        {
            Arm_SetSinglePose(ARM_RARM_INDEX, Jarm_pose_pd15[ARM_RARM_INDEX], false);
            pd13_flow = PD13_FLOW_PLACE;
        }
        break;
    case PD13_FLOW_PLACE:
    {
        /* 右臂检查到腕关节，到位或超时后再等待放置延时。 */
        const volatile float *pose = Jarm_pose_pd15[ARM_RARM_INDEX];
        if (Final_PoseReachedOrTimedOut(&single_timer,
                                        Final_ArmPoseWithinTolerance(ARM_RARM_INDEX, pose, ARM_JOINT_WRIST),
                                        NULL, pose, 1000U))
        {
            flow_deadline = HAL_GetTick() + 400U;
            pd13_flow = PD13_FLOW_RIGHT_DELAY;
        }
        break;
    }
    case PD13_FLOW_RIGHT_DELAY:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            gpio_pc11 = 0U;
            gpio_pc10 = 1U;
            flow_deadline = HAL_GetTick() + FINAL_PD13_VALVE_PULSE_MS;
            pd13_flow = PD13_FLOW_RIGHT_PULSE;
        }
        break;
    case PD13_FLOW_RIGHT_PULSE:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            gpio_pc10 = 0U;
            Arm_SetSinglePose(ARM_RARM_INDEX, arm_pose_pd14[ARM_RARM_INDEX], false);
            pd13_flow = PD13_FLOW_WAIT_PD14;
        }
        break;
    case PD13_FLOW_WAIT_PD14:
        if (Final_ArmPoseWithinTolerance(ARM_RARM_INDEX, arm_pose_pd14[ARM_RARM_INDEX], ARM_JOINT_WRIST))
            pd13_flow = PD13_FLOW_RETURN_ZERO;
        break;
    case PD13_FLOW_RETURN_ZERO:
        Arm_SetSinglePose(ARM_RARM_INDEX, final_pd13_zero_pose[ARM_RARM_INDEX], false);
        if (Final_SingleArmPoseReached(ARM_RARM_INDEX, final_pd13_zero_pose[ARM_RARM_INDEX]))
        {
            pd13_flow = PD13_FLOW_PREPARE2;
        }
        break;
    case PD13_FLOW_PREPARE2:
        Arm_SetDualPose(final_pd13_zero_pose, false);
        if (Final_DualArmPoseReached(final_pd13_zero_pose[ARM_LARM_INDEX], final_pd13_zero_pose[ARM_RARM_INDEX]))
        {
            path_name = L1_Public_Sky;
            pd13_flow = PD13_FLOW_PATH2;
        }
        break;
    case PD13_FLOW_PATH2:
        if (g_final_state.is_path_finish == L1_Public_Sky)
        {
            Arm_SetSinglePose(ARM_LARM_INDEX, Jarm_pose_pd15[ARM_LARM_INDEX], false);
            pd13_flow = PD13_FLOW_PLACE2;
        }
        break;
    case PD13_FLOW_PLACE2:
        if (Final_SingleArmPoseReached(ARM_LARM_INDEX, Jarm_pose_pd15[ARM_LARM_INDEX]))
        {
            flow_deadline = HAL_GetTick() + 400U;
            pd13_flow = PD13_FLOW_LEFT_DELAY;
        }
        break;
    case PD13_FLOW_LEFT_DELAY:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            gpio_pd0 = 0U;
            gpio_pd11 = 1U;
            flow_deadline = HAL_GetTick() + FINAL_PD13_VALVE_PULSE_MS;
            (void)Arm_ApplyJointTargetDegrees(ARM_LARM_INDEX, ARM_JOINT_SHOULDER,
                                              final_pd13_zero_pose[ARM_LARM_INDEX][ARM_JOINT_SHOULDER]);
            (void)Arm_ApplyJointTargetDegrees(ARM_RARM_INDEX, ARM_JOINT_SHOULDER,
                                              final_pd13_zero_pose[ARM_RARM_INDEX][ARM_JOINT_SHOULDER]);
            pd13_shoulder_tick = HAL_GetTick();
            pd13_flow = PD13_FLOW_LEFT_PULSE;
        }
        break;
    case PD13_FLOW_LEFT_PULSE:
        if ((int32_t)(HAL_GetTick() - flow_deadline) < 0)
            break;
        gpio_pd11 = 0U;
        pd13_flow = PD13_FLOW_SHOULDER_LEAD;
        /* 肩部和吹气并行，同一周期继续判断肩部延时。 */
    case PD13_FLOW_SHOULDER_LEAD:
        if (HAL_GetTick() - pd13_shoulder_tick >= 400U)
        {
            Arm_SetSinglePose(ARM_LARM_INDEX, final_pd13_zero_pose[ARM_LARM_INDEX], false);
            pd13_flow = PD13_FLOW_PLACE3;
        }
        break;
    case PD13_FLOW_PLACE3:
        if (Final_SingleArmPoseReached(ARM_LARM_INDEX, final_pd13_zero_pose[ARM_LARM_INDEX]))
        {
<<<<<<< HEAD
            Arm_ApplyDualPose(arm_pose_pd11[ARM_LARM_INDEX], arm_pose_pd11[ARM_RARM_INDEX]);
            Arm_ApplyDualPoseRotation(arm_pose_pd11[ARM_LARM_INDEX][ARM_JOINT_ROTATION],
                                     arm_pose_pd11[ARM_RARM_INDEX][ARM_JOINT_ROTATION]);
            path_name = Get_Ball;
=======
            Arm_SetDualPose(arm_pose_pd11, true);
            path_name = BACK_TO_HANDOFF_THEN_BALL_PICKUP;
>>>>>>> 80c2513b4878872375724e909fc6eebc75f6a2d3
            pd13_flow = PD13_FLOW_RETURN_ZERO_AND_PATH2;
        }
        break;
    case PD13_FLOW_RETURN_ZERO_AND_PATH2:
        if (Final_DualArmPoseReached(arm_pose_pd11[ARM_LARM_INDEX], arm_pose_pd11[ARM_RARM_INDEX]))
        {
            pd13_flow = PD13_FLOW_IDLE;
            active_key = AUTO_KEY_NONE;
        }
        break;
    default:
        break;
    }
}

static void Final_ProcessPD14(void)
{
    switch (pd14_flow)
    {
    case PD14_FLOW_PD10_PATH:
        if (g_final_state.is_path_finish == GO_TO_SLOPE)
        {
            pd10_slope_active = false;
            pd14_block_sequence = g_camera_block.sequence;
            pd14_block_accepted = g_camera_block.accepted;
            pd14_block_reference_xyz[0] = g_camera_block.x_m;
            pd14_block_reference_xyz[1] = g_camera_block.y_m;
            pd14_block_reference_xyz[2] = g_camera_block.z_m;
            pd14_block_reference_valid = g_camera_block.valid != 0U;
            pd14_flow = PD14_FLOW_CAMERA_WAIT;
        }
        break;
    case PD14_FLOW_CAMERA_WAIT:
        if (g_camera_block.sequence != pd14_block_sequence ||
            g_camera_block.accepted != pd14_block_accepted)
        {
            const bool block_stable = pd14_block_reference_valid &&
                                      g_camera_block.valid != 0U &&
                                      fabsf(g_camera_block.x_m - pd14_block_reference_xyz[0]) <= 0.01f &&
                                      fabsf(g_camera_block.y_m - pd14_block_reference_xyz[1]) <= 0.01f &&
                                      fabsf(g_camera_block.z_m - pd14_block_reference_xyz[2]) <= 0.01f;
            pd14_block_sequence = g_camera_block.sequence;
            pd14_block_accepted = g_camera_block.accepted;
            pd14_block_reference_xyz[0] = g_camera_block.x_m;
            pd14_block_reference_xyz[1] = g_camera_block.y_m;
            pd14_block_reference_xyz[2] = g_camera_block.z_m;
            pd14_block_reference_valid = g_camera_block.valid != 0U;
            if (block_stable)
            {
                pd14_block_stable_event = true;
                pd14_block_reference_valid = false;
                pd14_flow = PD14_FLOW_IDLE;
                pd11_flow = PD11_FLOW_IDLE;
                active_key = AUTO_KEY_PD11;
            }
        }
        break;
    default:
        break;
    }
}

static void Final_ProcessPD15(bool held)
{
    switch (pd15_flow)
    {
    case PD15_FLOW_IDLE:
        if (held)
        {
<<<<<<< HEAD
        case PD15_FLOW_IDLE:
            if (pd15_pressed)
            {
                laser_rising = false;
                place_path_done = false;
                pd15_flow = PD15_FLOW_ARM1;
            }
            break;
        case PD15_FLOW_ARM1:
            if (laser_stable_state)
            {
                laser_rising = false;
                gpio_pc11 = 1U;
                path_name = Build_Ball_L1;
                Arm_ApplyDualElbowPose(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]);
                pd15_elbow_deadline = HAL_GetTick() + 200U;
                pd15_elbow_wait_active = 1U;
                pd15_flow = PD15_FLOW_ARM2;
            }
            break;
        case PD15_FLOW_ARM2:
            if (pd15_elbow_wait_active != 0U &&
                (int32_t)(HAL_GetTick() - pd15_elbow_deadline) >= 0)
            {
                Arm_ApplyDualPosePreserveRotation(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]);
                pd15_elbow_wait_active = 0U;
            }
            else if (pd15_elbow_wait_active == 0U &&
                     Final_DualArmPoseReached(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]))
            {
                Arm_ApplyDualPosePreserveRotation(xarm_pose_pd13_1[ARM_LARM_INDEX], xarm_pose_pd13_1[ARM_RARM_INDEX]);
                pd15_flow = PD15_FLOW_PATH;
            }
            break;
        case PD15_FLOW_PATH:
            if (Final_DualArmPoseReached(xarm_pose_pd13_1[ARM_LARM_INDEX], xarm_pose_pd13_1[ARM_RARM_INDEX]) && g_final_state.is_path_finish == Build_Ball_L1)
            {
                Arm_ApplyDualPosePreserveRotation(xarm_pose_pd13_2[ARM_LARM_INDEX], xarm_pose_pd13_2[ARM_RARM_INDEX]);
                path_name = SHANG_L2;
                pd15_flow = PD15_FLOW_ARM_PREPARE;
            }
            break;
        case PD15_FLOW_ARM_PREPARE:
            if (g_final_state.is_path_finish == SHANG_L2)
            {
                Arm_ApplyDualPosePreserveRotation(xarm_pose_pd13_3[ARM_LARM_INDEX], xarm_pose_pd13_3[ARM_RARM_INDEX]);
                path_name = Build_Ball_L2;
                pd15_flow = PD15_FLOW_ARM_PREPARE2;
            }
            break;
        case PD15_FLOW_ARM_PREPARE2:
            if (g_final_state.is_path_finish == Build_Ball_L2)
            {
                Arm_ApplyDualPosePreserveRotation(xarm_pose_pd13_4[ARM_LARM_INDEX], xarm_pose_pd13_4[ARM_RARM_INDEX]);
                pd15_flow = PD15_FLOW_TEE;
            }
            break;
        case PD15_FLOW_TEE:
            if (Final_DualArmPoseReached(xarm_pose_pd13_4[ARM_LARM_INDEX], xarm_pose_pd13_4[ARM_RARM_INDEX]))
            {
                pd15_wait_deadline = HAL_GetTick() + 500U;
                pd15_flow = PD15_FLOW_PREPARE;
            }
            break;
        case PD15_FLOW_PREPARE:
            if ((int32_t)(HAL_GetTick() - pd15_wait_deadline) >= 0)
            {
                gpio_pc11 = 0U;
                gpio_pc10 = 1U;
                pd15_wait_deadline = HAL_GetTick() + 50U;
                pd15_flow = PD15_FLOW_PREPARE2;
            }
            break;
        case PD15_FLOW_PREPARE2:
            if ((int32_t)(HAL_GetTick() - pd15_wait_deadline) >= 0)
            {
                gpio_pc10 = 0U;
                pd15_wait_deadline = HAL_GetTick() + 500U;
                pd15_flow = PD15_FLOW_PREPARE3;
            }
            break;
        case PD15_FLOW_PREPARE3:
            if ((int32_t)(HAL_GetTick() - pd15_wait_deadline) >= 0)
            {
                Arm_ApplyDualPosePreserveRotation(arm_pose_pd11[ARM_LARM_INDEX], arm_pose_pd11[ARM_RARM_INDEX]);
                pd15_flow = PD15_FLOW_DONE;
            }
            break;
        case PD15_FLOW_DONE:
            if (Final_DualArmPoseReached(arm_pose_pd11[ARM_LARM_INDEX], arm_pose_pd11[ARM_RARM_INDEX]))
            {
                l2_down_flag = 1U;
                pd15_flow = PD15_FLOW_L2_DOWN;
            }
            break;
        case PD15_FLOW_L2_DOWN:
            if (l2_down_flag == 0U)
            {
                pd15_wait_deadline = HAL_GetTick() + 500U;
                pd15_flow = PD15_FLOW_WAIT_L2_DOWN;
            }
            break;
        case PD15_FLOW_WAIT_L2_DOWN:
            if ((int32_t)(HAL_GetTick() - pd15_wait_deadline) >= 0)
            {
                final_pe0_hold = 1U;
                pd15_wait_deadline = HAL_GetTick() + 1500U;
                pd15_flow = PD15_FLOW_PE0;
            }
            break;
        case PD15_FLOW_PE0:
            if ((int32_t)(HAL_GetTick() - pd15_wait_deadline) >= 0)
            {
                final_pe0_hold = 0U;
                pd15_wait_deadline = HAL_GetTick() + 500U;
                pd15_flow = PD15_FLOW_PE5;
            }
            break;
        case PD15_FLOW_PE5:
            if ((int32_t)(HAL_GetTick() - pd15_wait_deadline) >= 0)
            {
                final_pe5_trigger = 1U;
                pd15_wait_deadline = HAL_GetTick() + 500U;
                pd15_flow = PD15_FLOW_BACK;
            }
            break;
        case PD15_FLOW_BACK:
            if ((int32_t)(HAL_GetTick() - pd15_wait_deadline) >= 0)
            {
                path_name = QIU_BACK;
                pd15_stage = PD15_FIRST_PRESS;
                pd15_flow = PD15_FLOW_IDLE;
                active_key = AUTO_KEY_NONE;
            }
            break;
        default:
            break;
=======
            pd15_flow = PD15_FLOW_ARM1;
>>>>>>> 80c2513b4878872375724e909fc6eebc75f6a2d3
        }
        break;
    case PD15_FLOW_ARM1:
        if (laser_stable_state)
        {
            gpio_pc11 = 1U;
            path_name = TO_FIVE_COLOR_STONE_L2_PREP_POINT;
            Arm_SetDualJoint(xarm_pose_pd13, ARM_JOINT_ELBOW);
            flow_deadline = HAL_GetTick() + 200U;
            pd15_flow = PD15_FLOW_WAIT_ELBOW;
        }
        break;
    case PD15_FLOW_WAIT_ELBOW:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Arm_SetDualPose(xarm_pose_pd13, false);
            pd15_flow = PD15_FLOW_ARM2;
        }
        break;
    case PD15_FLOW_ARM2:
        if (Final_DualArmPoseReached(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]))
        {
            Arm_SetDualPose(xarm_pose_pd13_1, false);
            pd15_flow = PD15_FLOW_PATH;
        }
        break;
    case PD15_FLOW_PATH:
        if (Final_DualArmPoseReached(xarm_pose_pd13_1[ARM_LARM_INDEX], xarm_pose_pd13_1[ARM_RARM_INDEX]) && g_final_state.is_path_finish == TO_FIVE_COLOR_STONE_L2_PREP_POINT)
        {
            Arm_SetDualPose(xarm_pose_pd13_2, false);
            path_name = SHANG_L2;
            pd15_flow = PD15_FLOW_ARM_PREPARE;
        }
        break;
    case PD15_FLOW_ARM_PREPARE:
        if (g_final_state.is_path_finish == SHANG_L2)
        {
            Arm_SetDualPose(xarm_pose_pd13_3, false);
            path_name = TO_FIVE_COLOR_STONE_PLACE;
            pd15_flow = PD15_FLOW_ARM_PREPARE2;
        }
        break;
    case PD15_FLOW_ARM_PREPARE2:
        if (g_final_state.is_path_finish == TO_FIVE_COLOR_STONE_PLACE)
        {
            Arm_SetDualPose(xarm_pose_pd13_4, false);
            pd15_flow = PD15_FLOW_TEE;
        }
        break;
    case PD15_FLOW_TEE:
        if (Final_DualArmPoseReached(xarm_pose_pd13_4[ARM_LARM_INDEX], xarm_pose_pd13_4[ARM_RARM_INDEX]))
        {
            flow_deadline = HAL_GetTick() + 500U;
            pd15_flow = PD15_FLOW_PREPARE;
        }
        break;
    case PD15_FLOW_PREPARE:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            gpio_pc11 = 0U;
            gpio_pc10 = 1U;
            flow_deadline = HAL_GetTick() + 50U;
            pd15_flow = PD15_FLOW_PREPARE2;
        }
        break;
    case PD15_FLOW_PREPARE2:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            gpio_pc10 = 0U;
            flow_deadline = HAL_GetTick() + 500U;
            pd15_flow = PD15_FLOW_PREPARE3;
        }
        break;
    case PD15_FLOW_PREPARE3:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Arm_SetDualPose(arm_pose_pd11, false);
            pd15_flow = PD15_FLOW_DONE;
        }
        break;
    case PD15_FLOW_DONE:
        if (Final_DualArmPoseReached(arm_pose_pd11[ARM_LARM_INDEX], arm_pose_pd11[ARM_RARM_INDEX]))
        {
            l2_down_flag = 1U;
            pd15_flow = PD15_FLOW_L2_DOWN;
        }
        break;
    case PD15_FLOW_L2_DOWN:
        if (l2_down_flag == 0U)
        {
            flow_deadline = HAL_GetTick() + 500U;
            pd15_flow = PD15_FLOW_WAIT_L2_DOWN;
        }
        break;
    case PD15_FLOW_WAIT_L2_DOWN:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            final_pe0_hold = 1U;
            flow_deadline = HAL_GetTick() + 1500U;
            pd15_flow = PD15_FLOW_PE0;
        }
        break;
    case PD15_FLOW_PE0:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            final_pe0_hold = 0U;
            flow_deadline = HAL_GetTick() + 500U;
            pd15_flow = PD15_FLOW_PE5;
        }
        break;
    case PD15_FLOW_PE5:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            final_pe5_trigger = 1U;
            flow_deadline = HAL_GetTick() + 500U;
            pd15_flow = PD15_FLOW_BACK;
        }
        break;
    case PD15_FLOW_BACK:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            path_name = QIU_BACK;
            pd15_flow = PD15_FLOW_IDLE;
            active_key = AUTO_KEY_NONE;
        }
        break;
    default:
        break;
    }
}

static void Final_ProcessL2Cup(bool far_side, bool held)
{
    const path_name_e outbound = far_side ? GO_L2_FAR : GO_L2_NEAR;
    const path_name_e inbound = far_side ? BACK_L2_FAR : BACK_L2_NEAR;
    switch (pa_l2_flow)
    {
    case PA_L2_FLOW_IDLE:
        if (Final_PrepareCup(held, true, 200U))
            pa_l2_flow = PA_L2_FLOW_MOTOR1;
        break;
    case PA_L2_FLOW_MOTOR1:
        if (Cup_M3508Reached(590.0f, 610.0f))
        {
            Cup_SetTarget(10.0f, 125.0f, 98.0f, 96.0f);
            pa_l2_flow = PA_L2_FLOW_HOLD1;
        }
        break;
    case PA_L2_FLOW_HOLD1:
        if (Cup_Reached(10.0f, 125.0f, 98.0f, 96.0f))
        {
            path_name = outbound;
            pa_l2_flow = PA_L2_FLOW_PATH2;
        }
        break;
    case PA_L2_FLOW_PATH2:
        if (g_final_state.is_path_finish == outbound)
        {
            set_target_position(313.0f,2.0f,9.6f);
            flow_deadline = HAL_GetTick() + 1000U;
            pa_l2_flow = PA_L2_FLOW_PATH3;
        }
        break;
    case PA_L2_FLOW_PATH3:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Cup_SetTarget(10.0f, 545.0f, 98.0f, 96.0f);
            final_pe0_hold = 1U;
            flow_deadline = HAL_GetTick() + (far_side ? 1600U : 1700U);
            pa_l2_flow = PA_L2_FLOW_PATH4;
        }
        break;
    case PA_L2_FLOW_PATH4:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            final_pe0_hold = 0U;
            suction_target[ucup][2U] = 0.0f;
            suction_target[dcup][2U] = 0.0f;
            pa_l2_flow = PA_L2_FLOW_PATH5;
        }
        break;
    case PA_L2_FLOW_PATH5:
        if (Cup_M3508Reached(0.0f, 10.0f) && Cup_J4310Reached(0.0f))
        {
            gpio_pd3 = 0U;
            flow_deadline = HAL_GetTick() + 500U;
            pa_l2_flow = PA_L2_FLOW_CATCH2_WAIT;
        }
        break;
    case PA_L2_FLOW_CATCH2_WAIT:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Final_SetBlockPulse(true);
            flow_deadline = HAL_GetTick() + FINAL_BLOCK_PULSE_MS;
            pa_l2_flow = PA_L2_FLOW_CATCH2_WAIT2;
        }
        break;
    case PA_L2_FLOW_CATCH2_WAIT2:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Final_SetBlockPulse(false);
            final_pe1_hold = 1U;
            flow_deadline = HAL_GetTick() + 1000U;
            pa_l2_flow = PA_L2_FLOW_CATCH2;
        }
        break;
    case PA_L2_FLOW_CATCH2:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            final_pe1_hold = 0U;
            flow_deadline = HAL_GetTick() + 500U;
            pa_l2_flow = PA_L2_FLOW_CATCH3_WAIT;
        }
        break;
    case PA_L2_FLOW_CATCH3_WAIT:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            set_target_position(0.0f,0.0f,0.0f);
            flow_deadline = HAL_GetTick() + 1000U;
            pa_l2_flow = PA_L2_FLOW_CATCH3;
        }
        break;
    case PA_L2_FLOW_CATCH3:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            path_name = inbound;
            pa_l2_flow = PA_L2_FLOW_RETURN;
        }
        break;
    case PA_L2_FLOW_RETURN:
        if (g_final_state.is_path_finish == inbound)
        {
            if (far_side)
            {
                Cup_SetTarget(10.0f, 125.0f, 98.0f, 6.0f);
                suction_target[ucup][2U] = -90.0f;
            }
            else
                Cup_SetTarget(10.0f, 545.0f, 98.0f, 96.0f);
            pa_l2_flow = PA_L2_FLOW_IDLE;
            active_key = AUTO_KEY_NONE;
        }
        break;
    }
}

static void Final_ProcessPA12(void)
{
    if (final_first_flow != FINAL_FIRST_FLOW_IDLE)
    {
        Final_ProcessFirstFlow();
        if (final_first_flow == FINAL_FIRST_FLOW_IDLE)
            pa12_flow = PA12_FLOW_PREPARE;
        return;
    }
    switch (pa12_flow)
    {
    case PA12_FLOW_PREPARE:
        path_name = TO_L2_Tian;
        pa12_flow = PA12_FLOW_PATH;
        break;
    case PA12_FLOW_PATH:
        if (g_final_state.is_path_finish == TO_L2_Tian)
        {
            path_name = SHANG_L2;
            pa12_flow = PA12_FLOW_SHANG;
        }
        break;
    case PA12_FLOW_SHANG:
        if (g_final_state.is_path_finish == SHANG_L2)
        {
            path_name = L2_N_Tian;
            pa12_flow = PA12_FLOW_PLACE_LEFT;
        }
        break;
    case PA12_FLOW_PLACE_LEFT:
        if (g_final_state.is_path_finish == L2_N_Tian)
        {
            Arm_SetSinglePose(ARM_LARM_INDEX, Jarm_pose_pd15[ARM_LARM_INDEX], false);
            pa12_flow = PA12_FLOW_PLACE_LEFT2;
        }
        break;
    case PA12_FLOW_PLACE_LEFT2:
        if (Final_SingleArmPoseReached(ARM_LARM_INDEX, Jarm_pose_pd15[ARM_LARM_INDEX]))
        {
            gpio_pd11 = 1U;
            gpio_pd0 = 0U;
            flow_deadline = HAL_GetTick() + FINAL_PD13_VALVE_PULSE_MS;
            pa12_flow = PA12_FLOW_VALVE_LEFT;
        }
        break;
    case PA12_FLOW_VALVE_LEFT:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            gpio_pd11 = 0U;
            flow_deadline = HAL_GetTick() + 200U;
            pa12_flow = PA12_FLOW_RETURN_LEFT;
        }
        break;
    case PA12_FLOW_RETURN_LEFT:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Arm_SetSinglePose(ARM_LARM_INDEX, arm_pose_pd11[ARM_LARM_INDEX], false);
            path_name = L2_F_Tian;
            pa12_flow = PA12_FLOW_PLACE_RIGHT;
        }
        break;
    case PA12_FLOW_PLACE_RIGHT:
        if (g_final_state.is_path_finish == L2_F_Tian)
        {
            Arm_SetSinglePose(ARM_RARM_INDEX, Jarm_pose_pd15[ARM_RARM_INDEX], false);
            pa12_flow = PA12_FLOW_PLACE_RIGHT2;
        }
        break;
    case PA12_FLOW_PLACE_RIGHT2:
        if (Final_SingleArmPoseReached(ARM_RARM_INDEX, Jarm_pose_pd15[ARM_RARM_INDEX]))
        {
            gpio_pc10 = 1U;
            gpio_pc11 = 0U;
            flow_deadline = HAL_GetTick() + FINAL_PD13_VALVE_PULSE_MS;
            pa12_flow = PA12_FLOW_VALVE_RIGHT;
        }
        break;
    case PA12_FLOW_VALVE_RIGHT:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            gpio_pc10 = 0U;
            flow_deadline = HAL_GetTick() + 200U;
            pa12_flow = PA12_FLOW_RETURN_RIGHT;
        }
        break;
    case PA12_FLOW_RETURN_RIGHT:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Arm_SetSinglePose(ARM_RARM_INDEX, arm_pose_pd11[ARM_RARM_INDEX], false);
            pa12_flow = PA12_FLOW_DONE;
        }
        break;
    case PA12_FLOW_DONE:
        if (Final_SingleArmPoseReached(ARM_RARM_INDEX, arm_pose_pd11[ARM_RARM_INDEX]))
        {
            pa12_flow = PA12_FLOW_IDLE;
            active_key = AUTO_KEY_NONE;
        }
        break;
    default:
        break;
    }
}

static void Final_ProcessPD10_1Mode(bool held)
{
    if (pd10_1_stage == PD10_1_FIRST_PRESS)
    {
        if (Final_PrepareCup(held, true, 200U))
            pd10_1_stage = PD10_1_SECOND_PRESS;
        return;
    }

    if (pd10_1_flow == PD10_1_FLOW_IDLE)
    {
        if (!held)
            return;
        pd10_1_flow = PD10_1_FLOW_MOTOR1;
    }

    switch (pd10_1_flow)
    {
    case PD10_1_FLOW_MOTOR1:
        if (Cup_M3508Reached(590.0f, 610.0f))
        {
            Cup_SetTarget(10.0f, 125.0f, 98.0f, 96.0f);
            pd10_1_flow = PD10_1_FLOW_HOLD1;
        }
        break;
    case PD10_1_FLOW_HOLD1:
        if (Cup_Reached(10.0f, 125.0f, 98.0f, 96.0f))
        {
            path_name = TO_L2_Tian;
            pd10_1_flow = PD10_1_FLOW_PATH;
        }
        break;
    case PD10_1_FLOW_PATH:
        if (g_final_state.is_path_finish == TO_L2_Tian)
        {
            path_name = SHANG_L2;
            pd10_1_flow = PD10_1_FLOW_SHANG;
        }
        break;
    case PD10_1_FLOW_SHANG:
        if (g_final_state.is_path_finish == SHANG_L2)
        {
            path_name = L2_OPP_R;
            pd10_1_flow = PD10_1_FLOW_PATH3;
        }
        break;
    case PD10_1_FLOW_PATH3:
        if (g_final_state.is_path_finish == L2_OPP_R)
        {
            suction_target[dcup][2U] = 0.0f;
            pd10_1_flow = PD10_1_FLOW_CATCH2;
        }
        break;
    case PD10_1_FLOW_CATCH2:
        if (Cup_M3508Reached(0.0f, 10.0f))
        {
            Cup_SetTarget(260.0f, 830.0f, 8.0f, 6.0f);
            pd10_1_flow = PD10_1_FLOW_CATCH3;
        }
        break;
    case PD10_1_FLOW_CATCH3:
        if (Cup_Reached(260.0f, 830.0f, 8.0f, 6.0f))
        {
            suction_target[ucup][2U] = 0.0f;
            pd10_1_flow = PD10_1_FLOW_CATCH4;
        }
        break;
    case PD10_1_FLOW_CATCH4:
        if (Cup_J4310Reached(0.0f))
        {
            flow_deadline = HAL_GetTick() + 500U;
            pd10_1_flow = PD10_1_FLOW_CATCH5;
        }
        break;
    case PD10_1_FLOW_CATCH5:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            gpio_pd3 = 0U;
            flow_deadline = HAL_GetTick() + 500U;
            pd10_1_flow = PD10_1_FLOW_MOTOR2;
        }
        break;
    case PD10_1_FLOW_MOTOR2:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Final_SetBlockPulse(true);
            flow_deadline = HAL_GetTick() + FINAL_BLOCK_PULSE_MS;
            pd10_1_flow = PD10_1_FLOW_HOLD2;
        }
        break;
    case PD10_1_FLOW_HOLD2:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Final_SetBlockPulse(false);
            Cup_SetTarget(10.0f, 125.0f, 8.0f, 6.0f);
            flow_deadline = HAL_GetTick() + 1000U;
            path_name = L2_OPP_R_BACK;
            pd10_1_flow = PD10_1_FLOW_RETURN;
        }
        break;
    case PD10_1_FLOW_RETURN:
        if (g_final_state.is_path_finish == L2_OPP_R_BACK)
        {
            Cup_SetTarget(10.0f, 125.0f, 98.0f, 96.0f);
            l2_down_flag = 1U;
            pd10_1_flow = PD10_1_FLOW_L2_DOWN;
        }
        break;
    case PD10_1_FLOW_L2_DOWN:
        if (l2_down_flag == 0U)
        {
            flow_deadline = HAL_GetTick() + 500U;
            pd10_1_flow = PD10_1_FLOW_WAIT_L2_DOWN;
        }
        break;
    case PD10_1_FLOW_WAIT_L2_DOWN:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            final_pe0_hold = 1U;
            flow_deadline = HAL_GetTick() + 1500U;
            pd10_1_flow = PD10_1_FLOW_PE0;
        }
        break;
    case PD10_1_FLOW_PE0:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            final_pe0_hold = 0U;
            flow_deadline = HAL_GetTick() + 500U;
            pd10_1_flow = PD10_1_FLOW_PE5;
        }
        break;
    case PD10_1_FLOW_PE5:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            final_pe5_trigger = 1U;
            flow_deadline = HAL_GetTick() + 500U;
            pd10_1_flow = PD10_1_FLOW_BACK;
        }
        break;
    case PD10_1_FLOW_BACK:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            path_name = QIU_BACK;
            pd10_1_stage = PD10_1_FIRST_PRESS;
            pd10_1_flow = PD10_1_FLOW_IDLE;
            active_key = AUTO_KEY_NONE;
        }
        break;
    default:
        break;
    }
}

static void Final_ProcessPD11_1Mode(bool held)
{
    if (pd11_1_stage == PD11_1_FIRST_PRESS)
    {
        if (Final_PrepareCup(held, true, 200U))
            pd11_1_stage = PD11_1_SECOND_PRESS;
        return;
    }

    if (pd11_1_flow == PD11_1_FLOW_IDLE)
    {
        if (!held)
            return;
        pd11_1_flow = PD11_1_FLOW_MOTOR1;
    }

    switch (pd11_1_flow)
    {
    case PD11_1_FLOW_MOTOR1:
        if (Cup_M3508Reached(590.0f, 610.0f))
        {
            Cup_SetTarget(10.0f, 125.0f, 98.0f, 96.0f);
            pd11_1_flow = PD11_1_FLOW_HOLD1;
        }
        break;
    case PD11_1_FLOW_HOLD1:
        if (Cup_Reached(10.0f, 125.0f, 98.0f, 96.0f))
        {
            path_name = TO_L2_Tian;
            pd11_1_flow = PD11_1_FLOW_PATH;
        }
        break;
    case PD11_1_FLOW_PATH:
        if (g_final_state.is_path_finish == TO_L2_Tian)
        {
            path_name = SHANG_L2;
            pd11_1_flow = PD11_1_FLOW_SHANG;
        }
        break;
    case PD11_1_FLOW_SHANG:
        if (g_final_state.is_path_finish == SHANG_L2)
        {
            path_name = L2_OPP_L;
            pd11_1_flow = PD11_1_FLOW_PATH3;
        }
        break;
    case PD11_1_FLOW_PATH3:
        if (g_final_state.is_path_finish == L2_OPP_L)
        {
            suction_target[dcup][2U] = 0.0f;
            pd11_1_flow = PD11_1_FLOW_CATCH2;
        }
        break;
    case PD11_1_FLOW_CATCH2:
        if (Cup_M3508Reached(0.0f, 10.0f))
        {
            Cup_SetTarget(340.0f, 820.0f, 188.0f, 186.0f);
            pd11_1_flow = PD11_1_FLOW_CATCH3;
        }
        break;
    case PD11_1_FLOW_CATCH3:
        if (Cup_Reached(340.0f, 820.0f, 188.0f, 186.0f))
        {
            suction_target[ucup][2U] = 0.0f;
            pd11_1_flow = PD11_1_FLOW_CATCH4;
        }
        break;
    case PD11_1_FLOW_CATCH4:
        if (Cup_J4310Reached(0.0f))
        {
            flow_deadline = HAL_GetTick() + 500U;
            pd11_1_flow = PD11_1_FLOW_CATCH5;
        }
        break;
    case PD11_1_FLOW_CATCH5:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            gpio_pd3 = 0U;
            flow_deadline = HAL_GetTick() + 500U;
            pd11_1_flow = PD11_1_FLOW_MOTOR2;
        }
        break;
    case PD11_1_FLOW_MOTOR2:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Final_SetBlockPulse(true);
            flow_deadline = HAL_GetTick() + FINAL_BLOCK_PULSE_MS;
            pd11_1_flow = PD11_1_FLOW_HOLD2;
        }
        break;
    case PD11_1_FLOW_HOLD2:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Final_SetBlockPulse(false);
            Cup_SetTarget(10.0f, 125.0f, 188.0f, 186.0f);
            flow_deadline = HAL_GetTick() + 1000U;
            path_name = L2_OPP_L_BACK;
            pd11_1_flow = PD11_1_FLOW_RETURN;
        }
        break;
    case PD11_1_FLOW_RETURN:
        if ((int32_t)(HAL_GetTick() - flow_deadline) >= 0)
        {
            Cup_SetTarget(10.0f, 125.0f, 98.0f, 96.0f);
            pd11_1_stage = PD11_1_FIRST_PRESS;
            pd11_1_flow = PD11_1_FLOW_IDLE;
            active_key = AUTO_KEY_NONE;
        }
        break;
    default:
        break;
    }
}

static void Final_ProcessPA11_1Mode(bool held)
{
    switch (pa11_1_stage)
    {
    case 0U:
        if (held)
        {
            for (uint8_t arm = ARM_LARM_INDEX; arm <= ARM_RARM_INDEX; ++arm)
            {
                Arm_AutoExitIK(arm);
                Upper_SetArmIKTrajectoryBypass(arm, true);
            }
            Arm_SetDualPose(arm_pose_pd11, false);
            pa11_1_stage = 1U;
        }
        break;
    case 1U:
        if (Final_DualArmPoseReached(arm_pose_pd11[ARM_LARM_INDEX],
                                     arm_pose_pd11[ARM_RARM_INDEX]))
        {
            gpio_pc11 = 0U;
            gpio_pd0 = 0U;
            for (uint8_t arm = ARM_LARM_INDEX; arm <= ARM_RARM_INDEX; ++arm)
                Upper_SetArmIKTrajectoryBypass(arm, false);
            pa11_1_stage = 0U;
            active_key = AUTO_KEY_NONE;
        }
        break;
    default:
        pa11_1_stage = 0U;
        break;
    }
}

static uint8_t Final_RequestedKey(const uint8_t keys[2], bool pa6_low_mode)
{
    if ((keys[0] & (1U << 0U)) != 0U) return AUTO_KEY_PD10;
    if ((keys[0] & (1U << 1U)) != 0U) return AUTO_KEY_PD11;
    if ((keys[0] & (1U << 2U)) != 0U) return AUTO_KEY_PD12;
    if (pa6_low_mode && (keys[0] & (1U << 3U)) != 0U) return AUTO_KEY_PD13;
    if (pa6_low_mode && (keys[0] & (1U << 4U)) != 0U) return AUTO_KEY_PD14;
    if ((keys[0] & (1U << 5U)) != 0U) return AUTO_KEY_PD15;
    if (pa6_low_mode && (keys[0] & (1U << 6U)) != 0U) return AUTO_KEY_PA8;
    if ((keys[0] & (1U << 7U)) != 0U) return AUTO_KEY_PA11;
    if (pa6_low_mode && (keys[1] & (1U << 0U)) != 0U) return AUTO_KEY_PA12;
    return AUTO_KEY_NONE;
}

static void Final_SelectKey(uint8_t key)
{
    /* 按住当前键时只推进流程，不重复初始化。 */
    if (key == AUTO_KEY_NONE || key == active_key)
        return;
    if (active_key != AUTO_KEY_NONE)
        Final_ResetAllAutoState();
    active_key = key;
    if (key == AUTO_KEY_PD13 || key == AUTO_KEY_PA12)
    {
        final_first_flow = FINAL_FIRST_FLOW_START;
    }
    else if (key == AUTO_KEY_PD14)
    {
        path_name = GO_TO_SLOPE;
        pd14_flow = PD14_FLOW_PD10_PATH;
    }
}

static void Final_AutoStep(void)
{
    static uint8_t completed_key;
    static bool previous_pc3_low_mode;
    static bool previous_pc3_low_mode_valid;
    static bool previous_pa6_low_mode;
    static bool previous_pa6_low_mode_valid;
    static uint32_t laser_high_start_tick;
    static bool laser_high_timing;
    bool laser;
    bool entering_auto_mode;
    bool leaving_auto_mode;
    bool pa6_low_mode;
    bool auto_mode;
    bool pa6_high_mode;

    pa6_low_mode = (g_final_state.remote.switch_state & (1U << 0U)) != 0U;
    auto_mode = pc3_low_mode;
    pa6_high_mode = auto_mode && !pa6_low_mode;
    if (previous_pa6_low_mode_valid && previous_pa6_low_mode != pa6_low_mode &&
        (active_key == AUTO_KEY_PD10 || active_key == AUTO_KEY_PD11 || active_key == AUTO_KEY_PA8 ||
         active_key == AUTO_KEY_PA11 || active_key == AUTO_KEY_PD13))
        Final_ResetAllAutoState();
    previous_pa6_low_mode = pa6_low_mode;
    previous_pa6_low_mode_valid = true;
    entering_auto_mode = previous_pc3_low_mode_valid &&
                         !previous_pc3_low_mode && auto_mode;
    leaving_auto_mode = previous_pc3_low_mode_valid &&
                        previous_pc3_low_mode && !auto_mode;
    if (entering_auto_mode)
    {
        Arm_AutoExitIK(ARM_LARM_INDEX);
        Arm_AutoExitIK(ARM_RARM_INDEX);
        Final_ResetAllAutoState();
        completed_key = AUTO_KEY_NONE;
    }

    previous_pc3_low_mode = auto_mode;
    previous_pc3_low_mode_valid = true;

    if (!auto_mode)
    {
        if (leaving_auto_mode || active_key != AUTO_KEY_NONE || path_name != PATH_STATE_NO ||
            final_auto_selected_arm != ARM_LARM_INDEX)
            Final_ResetAllAutoState();
        final_auto_control_lock = 0U;
        completed_key = AUTO_KEY_NONE;
        laser_stable_state = false;
        laser_high_start_tick = 0U;
        laser_high_timing = false;
        return;
    }

    laser = WUSESHI_JIGUANG;
    if (laser)
    {
        if (!laser_high_timing)
        {
            laser_high_start_tick = HAL_GetTick();
            laser_high_timing = true;
        }
        if (!laser_stable_state &&
            (uint32_t)(HAL_GetTick() - laser_high_start_tick) >= FINAL_LASER_STABLE_MS)
        {
            laser_stable_state = true;
        }
    }
    else
    {
        laser_high_timing = false;
        laser_high_start_tick = 0U;
        laser_stable_state = false;
    }

    const uint8_t held_key = g_final_state.remote.online ?
                             Final_RequestedKey(g_final_state.remote.key, pa6_low_mode) : AUTO_KEY_NONE;
    /* 一次长按可推进等待阶段，完成或移交其他流程后不重复启动。 */
    if (held_key != completed_key)
    {
        completed_key = AUTO_KEY_NONE;
        Final_SelectKey(held_key);
    }
    const bool held = held_key != AUTO_KEY_NONE && held_key == active_key;
    final_auto_control_lock = active_key != AUTO_KEY_NONE ? 1U : 0U;

    switch (active_key)
    {
    case AUTO_KEY_PD10:
        if (pa6_high_mode)
            Final_ProcessPD10_1Mode(held);
        else
            Final_ProcessPD10(held);
        break;
    case AUTO_KEY_PD11:
        if (pa6_high_mode)
            Final_ProcessPD11_1Mode(held);
        else
            Final_ProcessPD11(held);
        break;
    case AUTO_KEY_PD12:
        Final_ProcessPD12(held);
        break;
    case AUTO_KEY_PD13:
        Final_ProcessPD13(held);
        break;
    case AUTO_KEY_PD14:
        Final_ProcessPD14();
        break;
    case AUTO_KEY_PD15:
        Final_ProcessPD15(held);
        break;
    case AUTO_KEY_PA8:
        Final_ProcessL2Cup(false, held);
        break;
    case AUTO_KEY_PA11:
        if (pa6_high_mode)
            Final_ProcessPA11_1Mode(held);
        else
            Final_ProcessL2Cup(true, held);
        break;
    case AUTO_KEY_PA12:
        Final_ProcessPA12();
        break;
    default:
        break;
    }

    if (held && active_key != held_key)
        completed_key = held_key;
    final_auto_control_lock = active_key != AUTO_KEY_NONE ? 1U : 0U;
}

void Final_Task(void *argument)
{
    (void)argument;

    for (;;)
    {
        send_to_final_t received_state;
        if (Final_QueueHandle != NULL &&
            osMessageQueueGet(Final_QueueHandle, &received_state, NULL, 0U) == osOK)
        {
            g_final_state = received_state;
        }
        Final_AutoStep();
        osDelay(1U);
    }
}
