#include "final_task.h"
#include "../Communication/guangdian.h"
#include <math.h>
#include <string.h>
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

volatile float g_camera_sky_ik_timeout_ms = 2500.0f; /* 相机目标IK到达超时时间，单位毫秒 */
volatile float g_camera_sky_z_descent_cm = 5.0f; /* 相机目标下降距离，单位厘米 */
volatile float g_camera_sky_z_descent_speed_cm_s = 10.0f; /* 相机目标下降速度，单位厘米每秒 */
volatile float g_camera_sky_z_descent_wait_ms = 1000.0f; /* 相机目标下降等待时间，单位毫秒 */

volatile float Jarm_pose_pd13_1[2][ARM_JOINT_COUNT] = {{0.0f, 134.40f, 57.37f, 14.58f, 0.0f},
                                                      {0.0f, 144.71f, 108.17f, -17.99f, 0.0f}};
volatile float Jarm_pose_pd15[2][ARM_JOINT_COUNT] = {{0.0f, 55.16f, 54.98f, 28.90f, 0.0f},
                                                    {0.0f, 38.31f, 44.62f, 20.97f, 0.0f}};
volatile float Jarm_pose_1[2][ARM_JOINT_COUNT] = {{0.0f, 40.00f, 10.00f, 0.00f, 0.0f},
                                                   {0.0f, 30.00f, 10.00f, 0.00f, 0.0f}};

volatile uint8_t active_key = AUTO_KEY_NONE; /* 当前自动流程按键 */

volatile pd11_stage_e pd11_stage = PD11_FIRST_PRESS; /* PD11 按键阶段 */
volatile pd12_stage_e pd12_stage = PD12_FIRST_PRESS; /* PD12 按键阶段 */
volatile pd13_stage_e pd13_stage = PD13_FIRST_PRESS; /* PD13 按键阶段 */
volatile pd15_stage_e pd15_stage = PD15_FIRST_PRESS; /* PD15 按键阶段 */
volatile pd10_1_stage_e pd10_1_stage = PD10_1_FIRST_PRESS; /* PD10 按键阶段 */
volatile pd11_1_stage_e pd11_1_stage = PD11_1_FIRST_PRESS; /* PD11_1 按键阶段 */

volatile pd11_flow_e pd11_flow = PD11_FLOW_IDLE; /* PD11 空闲流程 */
volatile pd12_flow_e pd12_flow = PD12_FLOW_IDLE; /* PD12 空闲流程 */
volatile pd13_flow_e pd13_flow = PD13_FLOW_IDLE; /* PD13 空闲流程 */
volatile pd14_flow_e pd14_flow = PD14_FLOW_IDLE; /* PD14 空闲流程 */
volatile pd15_flow_e pd15_flow = PD15_FLOW_IDLE; /* PD15 空闲流程 */
volatile pd10_1_flow_e pd10_1_flow = PD10_1_FLOW_IDLE;
volatile pa8_flow_e pa8_flow = PA8_FLOW_IDLE;
volatile pa11_stage_e pa11_stage = PA11_FIRST_PRESS;
volatile pa11_flow_e pa11_flow = PA11_FLOW_IDLE; /* PD10 空闲流程 */
volatile pd11_1_flow_e pd11_1_flow = PD11_1_FLOW_IDLE; /* PD11 高电平模式流程 */

static uint32_t pd11_wait_deadline; /* PD11 流程当前等待动作的截止节拍 */
static uint32_t pa8_wait_deadline;
static uint32_t pa11_wait_deadline; /* PD10_1 流程当前等待动作的截止节拍 */
static uint32_t pd10_1_wait_deadline; /* PD10_1 第二次流程等待动作的截止节拍 */
static uint32_t pd11_1_wait_deadline; /* PD11_1 第二次流程等待动作的截止节拍 */
static uint32_t pd12_wait_deadline; /* PD12 流程当前等待动作的截止节拍 */
static uint32_t pd15_wait_deadline; /* PD15 流程当前等待动作的截止节拍 */
static uint32_t pd15_elbow_deadline;
static uint8_t pd15_elbow_wait_active;
static uint8_t pd15_valve_pulse_active; /* PD15 阀门脉冲输出是否正在进行 */
static uint32_t pd15_valve_pulse_tick; /* PD15 阀门脉冲开始时刻 */
static uint8_t pd15_pose3_staged; /* pd15_pose3d 阶段 */
static uint32_t pd15_pose3_stage_tick; /* PD15 第三个机械臂姿态暂存时刻 */

volatile uint8_t final_auto_selected_arm = ARM_LARM_INDEX; /* 自动流程当前选中的机械臂编号 */
static uint8_t pa11_root_stage; /* PA11 根部关节往返动作阶段 */
static uint8_t pa12_root_stage; /* PA12 根部关节往返动作阶段 */
static uint8_t pd14_new_stage;
static uint8_t pd14_new_pd4_stage[2];
static uint8_t pd14_first_prepare_stage;
static uint32_t pd14_camera_sequence[2];
static uint32_t pd14_camera_accepted[2];
static uint32_t pd14_block_sequence;
static uint32_t pd14_block_accepted;
static float pd14_block_reference_xyz[3];
static bool pd14_block_reference_valid;
static bool pd14_block_stable_event;
static uint32_t pd14_prepare_start_tick;
static uint32_t pd14_visual_wait_start_tick;
static bool pd14_visual_wait_active;
static uint32_t pd14_yaw_start_tick;
static uint8_t pd14_yaw_update_mask;
static bool pd14_yaw_fallback_done;
static uint8_t pd4_pose_stage[2];
static uint8_t pd4_pose_pending;
static uint32_t pd4_pose_start_tick[2];
static uint8_t pd13_valve_pulse_active; /* PD13 阀门脉冲输出是否正在进行 */
static uint32_t pd13_valve_pulse_tick; /* PD13 阀门脉冲开始时刻 */
static uint8_t pd13_place_wait_active; /* PD13 放置动作等待是否正在进行 */
static uint32_t pd13_place_wait_tick; /* PD13 放置动作开始等待时刻 */
static uint8_t pd13_post_place_delay_active; /* PD13 后续放置延时是否正在进行 */
static uint32_t pd13_post_place_delay_tick; /* PD13 后续放置延时开始时刻 */
static uint8_t pd13_post_valve_pulse_active; /* PD13 后续阀门脉冲输出是否正在进行 */
static uint32_t pd13_post_valve_pulse_tick; /* PD13 后续阀门脉冲开始时刻 */
static uint8_t pd13_post_shoulder_lead_active; /* PD13 后续肩部提前动作是否正在进行 */
static uint32_t pd13_post_shoulder_lead_tick;
static final_first_flow_e final_first_flow = FINAL_FIRST_FLOW_IDLE;

static bool final_first_pressed;
static bool final_first_flow_active;
static uint32_t final_first_deadline;
static uint32_t final_camera_rx_ms[2];
static uint32_t final_camera_sequence[2];
static bool final_camera_seen[2];
static uint32_t final_camera_wait_deadline[2];
static uint32_t final_target_deadline[2];
static bool final_target_check_armed[2];
static bool final_camera_target_valid[2];
static float final_camera_target[2][3];
static float final_camera_stable_xyz[2][3];
static bool final_camera_stable_valid[2];
static uint32_t final_camera_stable_start_tick[2];
static float final_camera_yaw_deg[2];
static bool final_yaw_deferred[2];
static bool final_rotation_ready[2];
static bool final_z_descent_active[2];
static uint32_t final_z_descent_deadline[2];
static float final_z_descent_start_z[2];
static uint32_t final_z_descent_start_tick[2];
static uint8_t final_arm_return_stage[2];
static uint32_t final_arm_return_deadline[2];
volatile pa12_flow_e pa12_flow = PA12_FLOW_IDLE;
static bool pd10_pressed; /* PD10 按键边沿触发状态 */
static bool pd11_pressed; /* PD11 按键边沿触发状态 */
static bool pd12_pressed; /* PD12 按键边沿触发状态 */
static bool pd13_pressed; /* PD13 按键边沿触发状态 */
static bool pd14_pressed; /* PD14 按键边沿触发状态 */
static bool pd15_pressed; /* PD15 按键边沿触发状态 */
static bool pa8_pressed; /* PA8 按键边沿触发状态 */
static bool pa11_pressed; /* PA11 按键边沿触发状态 */
static bool pa12_pressed; /* PA12 按键边沿触发状态 */
static bool pd10_slope_active; /* PD10 斜坡动作是否正在执行 */
static bool laser_rising; /* 激光信号是否产生上升沿 */
static bool laser_stable_state; /* 经过滤波确认的激光稳定状态 */
static float pd14_yaw_target[2];
static float pd14_camera_yaw[2];
static bool pd14_yaw_deferred[2];
static bool camera_ik_follow_enabled; /* 相机坐标实时跟随 IK 状态 */
static uint32_t pa8_flow_deadline; /* PA8 双臂预备后的等待截止时间 */
static uint32_t pa8_camera_wait_deadline[2];
static uint32_t pa8_target_deadline[2];
static bool pa8_target_check_armed[2];
static pa8_stage_e pa8_stage = PA8_FIRST_PRESS;
static pa8_1_flow_e pa8_1_flow = PA8_1_FLOW_IDLE;
static bool pa8_camera_target_valid[2];
static float pa8_camera_target[2][3];
static float pa8_camera_yaw_deg[2];
static uint8_t pa8_arm_return_stage[2];
static uint32_t pa8_arm_return_deadline[2];

static bool Final_ChassisStopped(void)
{
    return fabsf(common.current_speed.vx) < 0.01f &&
           fabsf(common.current_speed.vy) < 0.01f &&
           fabsf(common.current_speed.vw) < 0.01f;
}

static void Final_ResetOtherKeys(uint8_t key);

static void Final_StopCameraIKFollow(void)
{
    if (!camera_ik_follow_enabled)
        return;
    Arm_AutoExitIK(ARM_RARM_INDEX);
    Upper_SetArmIKTrajectoryBypass(ARM_RARM_INDEX, true);
    camera_ik_follow_enabled = false;
}

static void Final_UpdateCameraIKTargets(void)
{
    float yaw_deg;

    if (!camera_ik_follow_enabled)
        return;
    if (!pa8_camera_target_valid[ARM_RARM_INDEX])
        return;
    Upper_SetArmIKTarget(ARM_RARM_INDEX, pa8_camera_target[ARM_RARM_INDEX][0],
                         pa8_camera_target[ARM_RARM_INDEX][1], pa8_camera_target[ARM_RARM_INDEX][2]);

    yaw_deg = pa8_camera_yaw_deg[ARM_RARM_INDEX];
    if (!isfinite(yaw_deg))
        yaw_deg = 0.0f;
    while (yaw_deg < 0.0f)
        yaw_deg += 360.0f;
    while (yaw_deg >= 360.0f)
        yaw_deg -= 360.0f;
    if (yaw_deg >= 280.0f)
        yaw_deg -= 360.0f;
    (void)Arm_ApplyJointTargetDegrees(ARM_RARM_INDEX, ARM_JOINT_ROTATION, yaw_deg);
}

static void Final_ResetAllAutoState(void)
{
    path_name = PATH_STATE_NO;
    final_chassis_approach_active = 0U;
    pd11_stage = PD11_FIRST_PRESS;
    pd10_1_stage = PD10_1_FIRST_PRESS;
    pd11_1_stage = PD11_1_FIRST_PRESS;
    pd12_stage = PD12_FIRST_PRESS;
    pd15_stage = PD15_FIRST_PRESS;
    pd13_flow = PD13_FLOW_IDLE;
    pd14_flow = PD14_FLOW_IDLE;
    pd14_yaw_target[ARM_LARM_INDEX] = 0.0f;
    pd14_yaw_target[ARM_RARM_INDEX] = 0.0f;
    pd14_camera_yaw[ARM_LARM_INDEX] = 0.0f;
    pd14_camera_yaw[ARM_RARM_INDEX] = 0.0f;
    pd14_yaw_deferred[ARM_LARM_INDEX] = false;
    pd14_yaw_deferred[ARM_RARM_INDEX] = false;
    pd11_flow = PD11_FLOW_IDLE;
    pd11_1_flow = PD11_1_FLOW_IDLE;
    pd10_1_flow = PD10_1_FLOW_IDLE;
    pd12_flow = PD12_FLOW_IDLE;
    pd15_flow = PD15_FLOW_IDLE;
    pd15_elbow_deadline = 0U;
    pd15_elbow_wait_active = 0U;
    pd13_stage = PD13_FIRST_PRESS;
    final_first_flow_active = false;
    pd14_new_stage = 0U;
    pd14_new_pd4_stage[0] = 0U;
    pd14_new_pd4_stage[1] = 0U;
    pd14_first_prepare_stage = 0U;
    pd14_camera_sequence[ARM_LARM_INDEX] = 0U;
    pd14_camera_sequence[ARM_RARM_INDEX] = 0U;
    pd14_camera_accepted[ARM_LARM_INDEX] = 0U;
    pd14_camera_accepted[ARM_RARM_INDEX] = 0U;
    pd14_prepare_start_tick = 0U;
    pd14_visual_wait_start_tick = 0U;
    pd14_visual_wait_active = false;
    pd14_yaw_start_tick = 0U;
    pd14_yaw_update_mask = 0U;
    pd14_yaw_fallback_done = false;
    pd4_pose_pending = 0U;
    pd4_pose_stage[0] = 0U;
    pd4_pose_stage[1] = 0U;
    pd4_pose_start_tick[0] = 0U;
    pd4_pose_start_tick[1] = 0U;

    pd14_flow = PD14_FLOW_IDLE;
    final_auto_selected_arm = ARM_LARM_INDEX;
    pa11_root_stage = 0U;
    pa12_root_stage = 0U;
    active_key = AUTO_KEY_NONE;
    pa8_flow_deadline = 0U;
    for (uint8_t arm = ARM_LARM_INDEX; arm <= ARM_RARM_INDEX; ++arm)
    {
        Upper_SetArmPD13ReturnTrajectory(arm, false);
        pa8_target_deadline[arm] = 0U;
        pa8_camera_target_valid[arm] = false;
        pa8_camera_target[arm][0] = 0.0f;
        pa8_camera_target[arm][1] = 0.0f;
        pa8_camera_target[arm][2] = 0.0f;
        pa8_camera_yaw_deg[arm] = 0.0f;
        pa8_target_check_armed[arm] = false;
        pa8_arm_return_stage[arm] = 0U;
        pa8_arm_return_deadline[arm] = 0U;
        pa8_camera_wait_deadline[arm] = 0U;
        final_rotation_ready[arm] = false;
        final_camera_target_valid[arm] = false;
        final_camera_stable_valid[arm] = false;
        final_camera_stable_start_tick[arm] = 0U;
        final_camera_stable_xyz[arm][0] = 0.0f;
        final_camera_stable_xyz[arm][1] = 0.0f;
        final_camera_stable_xyz[arm][2] = 0.0f;
        final_yaw_deferred[arm] = false;
        final_camera_yaw_deg[arm] = 0.0f;
        final_z_descent_active[arm] = false;
        final_z_descent_deadline[arm] = 0U;
        final_z_descent_start_z[arm] = 0.0f;
        final_z_descent_start_tick[arm] = 0U;
    }
    pa8_stage = PA8_FIRST_PRESS;
    pa8_1_flow = PA8_1_FLOW_IDLE;
    pd10_slope_active = false;
    pd10_pressed = false;
    pd11_pressed = false;
    pd12_pressed = false;
    pd13_pressed = false;
    pd14_pressed = false;
    pd15_pressed = false;
    pa8_pressed = false;
    pa11_pressed = false;
    pa12_pressed = false;
    laser_rising = false;
    if (pd13_valve_pulse_active != 0U)
        gpio_pc10 = 0U;
    pd13_valve_pulse_active = 0U;
    pd13_valve_pulse_tick = 0U;
    pd13_place_wait_active = 0U;
    pd13_place_wait_tick = 0U;
    pd13_post_place_delay_active = 0U;
    pd13_post_place_delay_tick = 0U;
    pd13_post_valve_pulse_active = 0U;
    pd13_post_valve_pulse_tick = 0U;
    pd13_post_shoulder_lead_active = 0U;
    pd13_post_shoulder_lead_tick = 0U;
    Final_ResetOtherKeys(AUTO_KEY_NONE);
    pd15_valve_pulse_active = 0U;
    pd15_valve_pulse_tick = 0U;
    pd15_pose3_staged = 0U;
    pd15_pose3_stage_tick = 0U;
}

static void Final_ResetOtherKeys(uint8_t key)
{
    if (key != AUTO_KEY_PD10)
        pd10_slope_active = false;

    if (key != AUTO_KEY_PD11)
    {
        pd11_stage = PD11_FIRST_PRESS;
        pd11_flow = PD11_FLOW_IDLE;
    }

    if (key != AUTO_KEY_PD12)
    {
        pd12_stage = PD12_FIRST_PRESS;
        pd12_flow = PD12_FLOW_IDLE;
    }

    if (key != AUTO_KEY_PD13)
    {
        pd13_stage = PD13_FIRST_PRESS;
    pd14_new_stage = 0U;
    pd14_new_pd4_stage[0] = 0U;
    pd14_new_pd4_stage[1] = 0U;
    pd14_first_prepare_stage = 0U;
    pd14_camera_sequence[ARM_LARM_INDEX] = 0U;
    pd14_camera_sequence[ARM_RARM_INDEX] = 0U;
    pd14_camera_accepted[ARM_LARM_INDEX] = 0U;
    pd14_camera_accepted[ARM_RARM_INDEX] = 0U;
    pd14_prepare_start_tick = 0U;
    pd14_visual_wait_start_tick = 0U;
    pd14_visual_wait_active = false;
    pd14_yaw_start_tick = 0U;
    pd14_yaw_update_mask = 0U;
    pd14_yaw_fallback_done = false;
    pd4_pose_pending = 0U;
    pd4_pose_stage[0] = 0U;
    pd4_pose_stage[1] = 0U;
    pd4_pose_start_tick[0] = 0U;
    pd4_pose_start_tick[1] = 0U;
        pd13_flow = PD13_FLOW_IDLE;
    }

    if (key != AUTO_KEY_PD14)
        pd14_flow = PD14_FLOW_IDLE;

    if (key != AUTO_KEY_PD15)
    {
        pd15_stage = PD15_FIRST_PRESS;
        pd15_flow = PD15_FLOW_IDLE;
    }

    if (pd13_post_valve_pulse_active != 0U)
        gpio_pd11 = 0U;
    pd13_post_place_delay_active = 0U;
    pd13_post_place_delay_tick = 0U;
    pd13_post_valve_pulse_active = 0U;
    pd13_post_valve_pulse_tick = 0U;
    pd13_post_shoulder_lead_active = 0U;
    pd13_post_shoulder_lead_tick = 0U;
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

static bool Final_SingleArmPoseReached(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT])
{
    static uint8_t last_arm;
    static const volatile float *last_pose;
    static uint32_t start_tick;
    static bool timer_started;
    uint32_t now;

    if (arm >= 2U || pose == NULL)
        return false;

    if (Final_ArmPoseWithinTolerance(arm, pose, ARM_JOINT_ELBOW))
    {
        timer_started = false;
        return true;
    }

    now = HAL_GetTick();
    if (!timer_started || last_arm != arm || last_pose != pose)
    {
        last_arm = arm;
        last_pose = pose;
        start_tick = now;
        timer_started = true;
    }

    if ((uint32_t)(now - start_tick) >= 3000U)
    {
        timer_started = false;
        return true;
    }

    return false;
}

static bool Final_DualArmPoseReached(const volatile float left_pose[ARM_JOINT_COUNT],
                                 const volatile float right_pose[ARM_JOINT_COUNT]) /* 按左右机械臂和关节索引存储的预设姿态角 */
{
    static const volatile float *last_left_pose;
    static const volatile float *last_right_pose;
    static uint32_t start_tick;
    static bool timer_started;
    bool reached = true;
    uint32_t now;

    for (uint8_t arm = 0U; arm < 2U; ++arm)
    {
        const volatile float *pose = arm == ARM_LARM_INDEX ? left_pose : right_pose;
        for (uint8_t joint = ARM_JOINT_ROOT; joint <= ARM_JOINT_ELBOW; ++joint)
        {
            if (fabsf(arm_feedback_angle[arm][joint] - pose[joint]) > ARM_REACH_TOLERANCE_DEG)
            {
                reached = false;
                break;
            }
        }
        if (!reached)
            break;
    }

    if (reached)
    {
        timer_started = false;
        return true;
    }

    now = HAL_GetTick();
    if (!timer_started || last_left_pose != left_pose || last_right_pose != right_pose)
    {
        last_left_pose = left_pose;
        last_right_pose = right_pose;
        start_tick = now;
        timer_started = true;
    }

    if ((uint32_t)(now - start_tick) >= 1000U)
    {
        timer_started = false;
        return true;
    }

    return false;
}

static bool Final_ArmIKTargetReached(uint8_t arm)
{
    for (uint8_t joint = ARM_JOINT_ROOT; joint < ARM_JOINT_COUNT; ++joint)
    {
        float error = arm_feedback_angle[arm][joint] - arm_target[arm][joint];
        if (joint == ARM_JOINT_ROTATION)
        {
            while (error > 180.0f)
                error -= 360.0f;
            while (error < -180.0f)
                error += 360.0f;
        }
        if (!isfinite(error) || fabsf(error) > 1.0f)
            return false;
        
    }
    return true;
}

static bool Final_RightArmIKTargetReached(void)
{
    return Final_ArmIKTargetReached(ARM_RARM_INDEX);
}


static void Final_ApplySelectedArmRoot(float degrees)
{
    uint8_t arm = (final_auto_selected_arm != ARM_LARM_INDEX) ? ARM_RARM_INDEX : ARM_LARM_INDEX;
    (void)Arm_ApplyJointTargetDegrees(arm, FINAL_ROOT_ROTATE_JOINT, degrees);
}

static void Final_SetArmVacuumPump(uint8_t arm)
{
    if (arm == ARM_LARM_INDEX)
    {
        gpio_pd0 = 1U;
        gpio_pd11 = 0U;
    }
    else
    {
        gpio_pc11 = 1U;
        gpio_pc10 = 0U;
    }
}

static void Final_ProcessPAFirstPress(bool pressed, uint32_t flow, uint32_t *deadline,
                                      uint32_t *next_flow, bool *completed)
{
    *next_flow = flow;
    *completed = false;

    switch (flow)
    {
        case 0U:
            if (pressed)
            {
                suction_target[ucup][2U] = 0.0f;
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
            if (fabsf(common.current_yaw - 1.57f) <= 0.05f)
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
    }
}

static void Final_ProcessFirstFlow(void)
{
    if (final_first_flow_active)
    {
        switch (final_first_flow)
        {
        case FINAL_FIRST_FLOW_IDLE:
            if (final_first_pressed)
            {
                for (uint8_t arm = ARM_LARM_INDEX; arm <= ARM_RARM_INDEX; ++arm)
                {
                    Arm_AutoExitIK(arm);
                    Upper_SetArmIKTrajectoryBypass(arm, true);
                }
                Arm_ApplyDualPosePreserveRotation(Jarm_pose_1[ARM_LARM_INDEX],
                                                  Jarm_pose_1[ARM_RARM_INDEX]);
                final_first_flow = FINAL_FIRST_FLOW_PATH1;
            }
            break;
        case FINAL_FIRST_FLOW_PATH1:
            if (Final_DualArmPoseReached(Jarm_pose_1[ARM_LARM_INDEX],
                                         Jarm_pose_1[ARM_RARM_INDEX]))
            {
                final_first_deadline = HAL_GetTick() + FINAL_SKY_VI_MS;
                final_first_flow = FINAL_FIRST_FLOW_PREPARE1;
            }
            break;
        case FINAL_FIRST_FLOW_PREPARE1:
            if ((int32_t)(HAL_GetTick() - final_first_deadline) >= 0)
            {
                for (uint8_t arm = ARM_LARM_INDEX; arm <= ARM_RARM_INDEX; ++arm)
                {
                    final_camera_rx_ms[arm] = g_camera_sky[arm].last_rx_ms;
                    final_camera_sequence[arm] = g_camera_sky[arm].sequence;
                    final_camera_seen[arm] = false;
                    final_target_deadline[arm] = 0U;
                    final_target_check_armed[arm] = false;
                    final_camera_target_valid[arm] = false;
                    final_camera_stable_valid[arm] = false;
                    final_camera_stable_start_tick[arm] = 0U;
                    final_camera_stable_xyz[arm][0] = 0.0f;
                    final_camera_stable_xyz[arm][1] = 0.0f;
                    final_camera_stable_xyz[arm][2] = 0.0f;
                    final_rotation_ready[arm] = false;
                    final_yaw_deferred[arm] = false;
                    final_z_descent_active[arm] = false;
                    final_z_descent_deadline[arm] = 0U;
                    final_z_descent_start_z[arm] = 0.0f;
                    final_z_descent_start_tick[arm] = 0U;
                    final_arm_return_stage[arm] = 0U;
                    final_arm_return_deadline[arm] = 0U;
                    final_camera_wait_deadline[arm] = HAL_GetTick() + 1000U;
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
                if (final_arm_return_stage[arm] >= 3U)
                    continue;
                both_finished = false;
                if (final_target_deadline[arm] == 0U)
                {
                    /* 通过检查后锁定坐标和角度，旋转期间不再读取新帧。 */
                    if (!final_camera_target_valid[arm])
                    {
                        const bool camera_updated =
                            g_camera_sky[arm].sequence != final_camera_sequence[arm] ||
                            g_camera_sky[arm].last_rx_ms != final_camera_rx_ms[arm];
                        if (!camera_updated &&
                            !final_camera_seen[arm] &&
                            (int32_t)(HAL_GetTick() - final_camera_wait_deadline[arm]) >= 0)
                        {
                            /* 相机超时时，未参与抓取的机械臂也要回到收臂姿态。 */
                            if (active_key == AUTO_KEY_PA12)
                            {
                                Upper_SetArmIKTrajectoryBypass(arm, false);
                                Arm_ApplySinglePose(arm, arm_pose_pd14[arm]);
                            }
                            final_arm_return_stage[arm] = 3U;
                            continue;
                        }
                        if (camera_updated)
                        {
                            const bool camera_coordinates_valid = isfinite(g_camera_sky[arm].x_m) &&
                                                                  isfinite(g_camera_sky[arm].y_m) &&
                                                                  isfinite(g_camera_sky[arm].z_m) &&
                                                                  isfinite(g_camera_sky[arm].yaw_deg);
                            const uint32_t now = HAL_GetTick();
                            bool coordinate_jump_too_large = false;

                            final_camera_rx_ms[arm] = g_camera_sky[arm].last_rx_ms;
                            final_camera_sequence[arm] = g_camera_sky[arm].sequence;
                            final_camera_seen[arm] = true;
                            if (!camera_coordinates_valid)
                            {
                                final_camera_stable_valid[arm] = false;
                                final_camera_target_valid[arm] = false;
                                final_camera_stable_start_tick[arm] = 0U;
                            }
                            else
                            {
                                if (final_camera_stable_valid[arm])
                                {
                                    coordinate_jump_too_large =
                                        fabsf(g_camera_sky[arm].x_m - final_camera_stable_xyz[arm][0]) > 1.0f ||
                                        fabsf(g_camera_sky[arm].y_m - final_camera_stable_xyz[arm][1]) > 1.0f ||
                                        fabsf(g_camera_sky[arm].z_m - final_camera_stable_xyz[arm][2]) > 1.0f;
                                }
                                final_camera_stable_xyz[arm][0] = g_camera_sky[arm].x_m;
                                final_camera_stable_xyz[arm][1] = g_camera_sky[arm].y_m;
                                final_camera_stable_xyz[arm][2] = g_camera_sky[arm].z_m;
                                if (!final_camera_stable_valid[arm] || coordinate_jump_too_large)
                                {
                                    final_camera_stable_valid[arm] = true;
                                    final_camera_stable_start_tick[arm] = now;
                                    final_camera_target_valid[arm] = false;
                                }
                                else if ((uint32_t)(now - final_camera_stable_start_tick[arm]) >= 500U)
                                {
                                    final_camera_target[arm][0] = g_camera_sky[arm].x_m + g_camera_sky_target_offset_cm[arm][0];
                                    final_camera_target[arm][1] = g_camera_sky[arm].y_m + g_camera_sky_target_offset_cm[arm][1];
                                    final_camera_target[arm][2] = g_camera_sky[arm].z_m + g_camera_sky_target_offset_cm[arm][2];
                                    final_camera_yaw_deg[arm] = g_camera_sky[arm].yaw_deg;
                                    if (final_camera_yaw_deg[arm] < 0.0f)
                                        final_camera_yaw_deg[arm] = 0.0f;
                                    else if (final_camera_yaw_deg[arm] > 360.0f)
                                        final_camera_yaw_deg[arm] = 360.0f;
                                    final_yaw_deferred[arm] = final_camera_yaw_deg[arm] > 270.0f;
                                    final_camera_target_valid[arm] = true;
                                }
                            }
                        }
                    }
                    if (!final_camera_target_valid[arm])
                        continue;
                    final_rotation_ready[arm] = false;
                    if (!Final_ChassisStopped() ||
                        !Upper_IsArmIKTargetReachable(arm, final_camera_target[arm]))
                    {
                        final_camera_target_valid[arm] = false;
                        final_target_check_armed[arm] = false;
                        final_rotation_ready[arm] = false;
                        final_target_deadline[arm] = 0U;
                        continue;
                    }
                    {
                        const float rotation_target = final_yaw_deferred[arm] ?
                                                          0.0f : final_camera_yaw_deg[arm];
                        (void)Arm_ApplyJointTargetDegrees(arm, ARM_JOINT_ROTATION, rotation_target);
                        const float rotation_feedback = arm_feedback_angle[arm][ARM_JOINT_ROTATION];
                        if (!isfinite(rotation_feedback) || fabsf(rotation_feedback - rotation_target) > ARM_REACH_TOLERANCE_DEG)
                            continue;
                        if (!Arm_AutoEnterIK(arm, final_camera_target[arm],
                                             rotation_target + arm_feedback_angle[arm][ARM_JOINT_ROOT]))
                            continue;
                        final_rotation_ready[arm] = true;
                        float ik_timeout_ms = g_camera_sky_ik_timeout_ms;
                        if (!isfinite(ik_timeout_ms) || ik_timeout_ms <= 0.0f)
                            ik_timeout_ms = 2000.0f;
                        final_target_deadline[arm] = HAL_GetTick() + (uint32_t)ik_timeout_ms;
                    }
                }
                if (!final_target_check_armed[arm])
                {
                    if (arm_debug_ik_target_valid[arm] == 0U ||
                        arm_debug_target_source[arm] != 2U)
                        continue;
                    final_target_check_armed[arm] = true;
                    continue;
                }
                if (!final_z_descent_active[arm])
                {
                    if (final_camera_target_valid[arm] &&
                        !Final_ArmIKTargetReached(arm) &&
                        (int32_t)(HAL_GetTick() - final_target_deadline[arm]) < 0)
                        continue;
                    if (final_camera_target_valid[arm] && Final_ArmIKTargetReached(arm))
                    {
                        float descent_speed = g_camera_sky_z_descent_speed_cm_s;
                        float descent_distance = g_camera_sky_z_descent_cm;
                        uint32_t descent_wait_ms;
                        if (!isfinite(descent_speed) || descent_speed <= 0.0f)
                            descent_speed = 1.0f;
                        if (!isfinite(descent_distance) || descent_distance <= 0.0f)
                            descent_distance = 1.0f;
                        descent_wait_ms = (uint32_t)((isfinite(g_camera_sky_z_descent_wait_ms) &&
                                                     g_camera_sky_z_descent_wait_ms > 0.0f) ?
                                                    g_camera_sky_z_descent_wait_ms : 500.0f);
                        if (descent_wait_ms == 0U)
                            descent_wait_ms = 1U;
                        Upper_SetArmIKTrajectoryBypass(arm, true);
                        Upper_SetArmIKFixedTarget(arm, false);
                        final_z_descent_start_z[arm] = final_camera_target[arm][2];
                        final_z_descent_start_tick[arm] = HAL_GetTick();
                        final_z_descent_deadline[arm] = final_z_descent_start_tick[arm] + descent_wait_ms;
                        final_z_descent_active[arm] = true;
                        continue;
                    }
                }
                else
                {
                    uint32_t elapsed_ms = HAL_GetTick() - final_z_descent_start_tick[arm];
                    float descent_speed = g_camera_sky_z_descent_speed_cm_s;
                    float descent_distance = g_camera_sky_z_descent_cm;
                    float descent_cm;
                    if (!isfinite(descent_speed) || descent_speed <= 0.0f)
                        descent_speed = 1.0f;
                    if (!isfinite(descent_distance) || descent_distance <= 0.0f)
                        descent_distance = 1.0f;
                    descent_cm = fminf(descent_distance, (float)elapsed_ms * 0.001f * descent_speed);
                    float descent_z = final_z_descent_start_z[arm] -
                                      descent_cm;
                    Upper_SetArmIKTarget(arm, final_camera_target[arm][0],
                                         final_camera_target[arm][1], descent_z);
                    if (descent_cm < descent_distance &&
                        (int32_t)(HAL_GetTick() - final_z_descent_deadline[arm]) < 0)
                        continue;
                }
                if (final_arm_return_stage[arm] == 0U)
                {
                    Arm_AutoExitIK(arm);
                    Upper_SetArmPD13ReturnTrajectory(arm, true);
                    Upper_SetArmIKTrajectoryBypass(arm, false);
                    Arm_ApplySingleShoulderPose(arm, arm_pose_pd14[arm]);
                    final_arm_return_deadline[arm] = HAL_GetTick() + 200U;
                    final_arm_return_stage[arm] = 1U;
                }
                else if (final_arm_return_stage[arm] == 1U &&
                         (int32_t)(HAL_GetTick() - final_arm_return_deadline[arm]) >= 0)
                {
                    Arm_ApplySinglePoseExceptShoulder(arm, arm_pose_pd14[arm]);
                    final_arm_return_deadline[arm] = HAL_GetTick() + 200U;
                    final_arm_return_stage[arm] = 2U;
                }
                else if (final_arm_return_stage[arm] == 2U &&
                         (int32_t)(HAL_GetTick() - final_arm_return_deadline[arm]) >= 0)
                {
                    /* 各电机已保存回收轨迹时长，后续目标恢复普通规划。 */
                    Upper_SetArmPD13ReturnTrajectory(arm, false);
                    if (final_yaw_deferred[arm])
                        (void)Arm_ApplyJointTargetDegrees(arm, ARM_JOINT_ROTATION,
                                                          360.0f - final_camera_yaw_deg[arm]);
                    final_arm_return_stage[arm] = 3U;
                }
            }
            if (both_finished)
            {
                final_first_deadline = HAL_GetTick() + 1000U;
                final_first_flow = FINAL_FIRST_FLOW_PD14_CHECK;
            }
            break;
        }
        case FINAL_FIRST_FLOW_WAIT_SECOND2:
            if ((int32_t)(HAL_GetTick() - final_first_deadline) >= 0)
                final_first_flow = FINAL_FIRST_FLOW_MOTOR1;
            break;
        case FINAL_FIRST_FLOW_MOTOR1:
            for (uint8_t arm = ARM_LARM_INDEX; arm <= ARM_RARM_INDEX; ++arm)
            {
                Arm_AutoExitIK(arm);
                Upper_SetArmIKTrajectoryBypass(arm, false);
                Arm_ApplySingleShoulderPose(arm, arm_pose_pd14[arm]);
            }
            final_first_deadline = HAL_GetTick() + 200U;
            final_first_flow = FINAL_FIRST_FLOW_PD14_WAIT;
            break;
        case FINAL_FIRST_FLOW_PD14_WAIT:
            if ((int32_t)(HAL_GetTick() - final_first_deadline) >= 0)
            {
                Arm_ApplySinglePoseExceptShoulder(ARM_LARM_INDEX, arm_pose_pd14[ARM_LARM_INDEX]);
                Arm_ApplySinglePoseExceptShoulder(ARM_RARM_INDEX, arm_pose_pd14[ARM_RARM_INDEX]);
                final_first_deadline = HAL_GetTick() + 1000U;
                final_first_flow = FINAL_FIRST_FLOW_PD14_CHECK;
            }
            break;
        case FINAL_FIRST_FLOW_PD14_CHECK:
            /* 两臂均到位或等待超时后结束首段，旋转轴按实际下发角度判断。 */
            if ((int32_t)(HAL_GetTick() - final_first_deadline) < 0)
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
            final_first_flow_active = false;
            break;
        default:
            break;
        }
        return;
    }
}

static void Final_ProcessPD10(void)
{
    if (!pd10_slope_active)
    {
        if (pd10_pressed)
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

static void Final_ProcessPD11(void)
{
    switch (pd11_stage)
    {
    case PD11_FIRST_PRESS:
        switch (pd11_flow)
        {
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
            if (fabsf(common.current_yaw - 1.57f) <= 0.05f)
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
        }
        break;

    case PD11_SECOND_PRESS:
        switch (pd11_flow)
        {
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
                path_name = BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF;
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
        }
        break;
    default:
        break;
    }
}

static void Final_ProcessPD12(void)
{
    switch (pd12_stage)
    {
    case PD12_FIRST_PRESS:
        switch (pd12_flow)
        {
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
            if (fabsf(common.current_yaw - 1.57f) <= 0.05f)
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
        }
        break;

    case PD12_SECOND_PRESS:
        switch (pd12_flow)
        {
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
                path_name = TO_NEAR_L1_PRIVATE_BIG_BLOCK;
                pd12_flow = PD12_FLOW_PATH2;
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
                path_name = BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF;
                pd12_flow = PD12_FLOW_RETURN;
            }
            break;
        case PD12_FLOW_RETURN:
            if (g_final_state.is_path_finish == BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF)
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
        }
        break;
    }
}

static void Final_ProcessPD13(void)
{
    float yaw_deg;

    final_first_pressed = pd13_pressed;
    if (final_first_flow_active)
    {
        Final_ProcessFirstFlow();
        if (!final_first_flow_active)
        {
            pd13_stage = PD13_FIRST_PRESS;
            pd13_flow = PD13_FLOW_PREPARE;
        }
        return;
    }
    else
    {
    switch (pd13_flow)
    {
    case PD13_FLOW_IDLE:
        if (pd13_pressed)
            pd13_flow = PD13_FLOW_PREPARE;
        break;
    case PD13_FLOW_PREPARE:
        Arm_ApplyDualPosePreserveRotation(final_pd13_zero_pose[ARM_LARM_INDEX],
                                          final_pd13_zero_pose[ARM_RARM_INDEX]);
        if (Final_DualArmPoseReached(final_pd13_zero_pose[ARM_LARM_INDEX], final_pd13_zero_pose[ARM_RARM_INDEX]))
        {
            path_name = TO_NEAR_L1_PRIVATE_SKY_BLOCK;
            pd13_flow = PD13_FLOW_PATH;
        }
        break;
    case PD13_FLOW_PATH:
        if (g_final_state.is_path_finish == TO_NEAR_L1_PRIVATE_SKY_BLOCK)
        {
            pd13_place_wait_active = 0U;
            Arm_ApplySinglePosePreserveRotation(ARM_RARM_INDEX,
                                                Jarm_pose_pd15[ARM_RARM_INDEX]);
            pd13_flow = PD13_FLOW_PLACE;
        }
        break;
    case PD13_FLOW_PLACE:

        if (pd13_valve_pulse_active != 0U)
        {
            if ((int32_t)(HAL_GetTick() - pd13_valve_pulse_tick) >= FINAL_PD13_VALVE_PULSE_MS)
            {
                gpio_pc10 = 0U;
                pd13_valve_pulse_active = 0U;
                Arm_ApplySinglePosePreserveRotation(ARM_RARM_INDEX,
                                                    arm_pose_pd14[ARM_RARM_INDEX]);
                pd13_flow = PD13_FLOW_WAIT_PD14;
            }
        }
        else if (!Final_ArmPoseWithinTolerance(ARM_RARM_INDEX, Jarm_pose_pd15[ARM_RARM_INDEX], ARM_JOINT_WRIST))
        {
            /* 右臂离开放置姿态后重新计时，超时不能代替到位。 */
            pd13_place_wait_active = 0U;
        }
        else if (pd13_place_wait_active == 0U)
        {
            pd13_place_wait_tick = HAL_GetTick();
            pd13_place_wait_active = 1U;
        }
        else if ((uint32_t)(HAL_GetTick() - pd13_place_wait_tick) >= 400U)
        {
            gpio_pc11 = 0U;
            gpio_pc10 = 1U;
            pd13_place_wait_active = 0U;
            pd13_valve_pulse_tick = HAL_GetTick();
            pd13_valve_pulse_active = 1U;
        }
        break;
    case PD13_FLOW_WAIT_PD14:
        if (Final_ArmPoseWithinTolerance(ARM_RARM_INDEX, arm_pose_pd14[ARM_RARM_INDEX], ARM_JOINT_WRIST))
            pd13_flow = PD13_FLOW_RETURN_ZERO;
        break;
    case PD13_FLOW_RETURN_ZERO:
        Arm_ApplySinglePosePreserveRotation(ARM_RARM_INDEX,
                                            final_pd13_zero_pose[ARM_RARM_INDEX]);
        if (Final_SingleArmPoseReached(ARM_RARM_INDEX, final_pd13_zero_pose[ARM_RARM_INDEX]))
        {
            pd13_flow = PD13_FLOW_PREPARE2;
        }
        break;
    case PD13_FLOW_PREPARE2:
        Arm_ApplyDualPosePreserveRotation(final_pd13_zero_pose[ARM_LARM_INDEX],
                                          final_pd13_zero_pose[ARM_RARM_INDEX]);
        if (Final_DualArmPoseReached(final_pd13_zero_pose[ARM_LARM_INDEX], final_pd13_zero_pose[ARM_RARM_INDEX]))
        {
            path_name = TO_NEAR_L1_PUBLIC_SKY_BLOCK;
            pd13_flow = PD13_FLOW_PATH2;
        }
        break;
    case PD13_FLOW_PATH2:
        if (g_final_state.is_path_finish == TO_NEAR_L1_PUBLIC_SKY_BLOCK)
        {
            pd13_post_place_delay_active = 0U;
            pd13_post_valve_pulse_active = 0U;
            pd13_post_shoulder_lead_active = 0U;
            Arm_ApplySinglePosePreserveRotation(ARM_LARM_INDEX,
                                                Jarm_pose_pd15[ARM_LARM_INDEX]);
            pd13_flow = PD13_FLOW_PLACE2;
        }
        break;
    case PD13_FLOW_PLACE2:
        if (pd13_post_valve_pulse_active == 0U && pd13_post_shoulder_lead_active == 0U)
        {
            if (pd13_post_place_delay_active == 0U &&
                Final_SingleArmPoseReached(ARM_LARM_INDEX,
                                           Jarm_pose_pd15[ARM_LARM_INDEX]))
            {
                pd13_post_place_delay_tick = HAL_GetTick();
                pd13_post_place_delay_active = 1U;
            }
            if (pd13_post_place_delay_active != 0U &&
                (int32_t)(HAL_GetTick() - pd13_post_place_delay_tick) >= 400U)
            {
                pd13_post_place_delay_active = 0U;
                gpio_pd0 = 0U;
                gpio_pd11 = 1U;
                pd13_post_valve_pulse_tick = HAL_GetTick();
                pd13_post_valve_pulse_active = 1U;

                (void)Arm_ApplyJointTargetDegrees(ARM_LARM_INDEX, ARM_JOINT_SHOULDER,
                                                  final_pd13_zero_pose[ARM_LARM_INDEX][ARM_JOINT_SHOULDER]);
                (void)Arm_ApplyJointTargetDegrees(ARM_RARM_INDEX, ARM_JOINT_SHOULDER,
                                                  final_pd13_zero_pose[ARM_RARM_INDEX][ARM_JOINT_SHOULDER]);
                pd13_post_shoulder_lead_tick = HAL_GetTick();
                pd13_post_shoulder_lead_active = 1U;
            }
        }
        if (pd13_post_valve_pulse_active != 0U &&
            (int32_t)(HAL_GetTick() - pd13_post_valve_pulse_tick) >= FINAL_PD13_VALVE_PULSE_MS)
        {
            gpio_pd11 = 0U;
            pd13_post_valve_pulse_active = 0U;
        }
        if (pd13_post_shoulder_lead_active != 0U &&
            (int32_t)(HAL_GetTick() - pd13_post_shoulder_lead_tick) >= 400U)
        {
            pd13_post_shoulder_lead_active = 0U;
            Arm_ApplySinglePosePreserveRotation(ARM_LARM_INDEX,
                                                final_pd13_zero_pose[ARM_LARM_INDEX]);
            pd13_flow = PD13_FLOW_PLACE3;
        }
        break;
    case PD13_FLOW_PLACE3:
        if (Final_SingleArmPoseReached(ARM_LARM_INDEX, final_pd13_zero_pose[ARM_LARM_INDEX]))
        {
            Arm_ApplyDualPose(arm_pose_pd11[ARM_LARM_INDEX], arm_pose_pd11[ARM_RARM_INDEX]);
            Arm_ApplyDualPoseRotation(arm_pose_pd11[ARM_LARM_INDEX][ARM_JOINT_ROTATION],
                                     arm_pose_pd11[ARM_RARM_INDEX][ARM_JOINT_ROTATION]);
            path_name = BACK_TO_HANDOFF_THEN_BALL_PICKUP;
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
            pd14_block_reference_valid = true;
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
            if (block_stable)
            {
                pd14_block_stable_event = true;
                pd14_block_reference_valid = false;
                pd14_flow = PD14_FLOW_IDLE;
                pd11_stage = PD11_FIRST_PRESS;
                pd11_flow = PD11_FLOW_IDLE;
                active_key = AUTO_KEY_PD11;
            }
        }
        break;
    default:
        break;
    }
}

static void Final_ProcessPD15(void)
{
    static bool place_path_done;

    switch (pd15_stage)
    {
    case PD15_FIRST_PRESS:
        switch (pd15_flow)
        {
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
                path_name = TO_FIVE_COLOR_STONE_L2_PREP_POINT;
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
            if (Final_DualArmPoseReached(xarm_pose_pd13_1[ARM_LARM_INDEX], xarm_pose_pd13_1[ARM_RARM_INDEX]) && g_final_state.is_path_finish == TO_FIVE_COLOR_STONE_L2_PREP_POINT)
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
                path_name = TO_FIVE_COLOR_STONE_PLACE;
                pd15_flow = PD15_FLOW_ARM_PREPARE2;
            }
            break;
        case PD15_FLOW_ARM_PREPARE2:
            if (g_final_state.is_path_finish == TO_FIVE_COLOR_STONE_PLACE)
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
        }
        break;
    }
}

static void Final_ProcessPA8(void)
{
    switch (pa8_stage)
    {
    case PA8_FIRST_PRESS:
        {
            uint32_t next_flow;
            bool completed;
            Final_ProcessPAFirstPress(pa8_pressed, (uint32_t)pa8_flow,
                                    &pa8_wait_deadline, &next_flow, &completed);
            if (completed)
                pa8_stage = PA8_SECOND_PRESS;
            pa8_flow = (pa8_flow_e)next_flow;
        }
        break;

    case PA8_SECOND_PRESS:
        switch (pa8_flow)
        {
        case PA8_FLOW_MOTOR1:
            if (Cup_M3508Reached(590.0f, 610.0f))
            {
                Cup_SetTarget(10.0f, 125.0f, 98.0f, 96.0f);
                pa8_flow = PA8_FLOW_HOLD1;
            }
            break;
        case PA8_FLOW_HOLD1:
            if (Cup_Reached(10.0f, 125.0f, 98.0f, 96.0f))
            {
                path_name = GO_L2_NEAR;
                pa8_flow = PA8_FLOW_PATH2;
            }
            break;
        case PA8_FLOW_PATH2:
            if (g_final_state.is_path_finish == GO_L2_NEAR)
            {
                set_target_position(313.0f,2.0f,9.6f);
                pa8_wait_deadline = HAL_GetTick() + 1000U;
                pa8_flow = PA8_FLOW_PATH3;
            }
            break;
        case PA8_FLOW_PATH3:
            if ((int32_t)(HAL_GetTick() - pa8_wait_deadline) >= 0)
            {
                Cup_SetTarget(10.0f, 545.0f, 98.0f, 96.0f);
                final_pe0_hold = 1U;
                pa8_wait_deadline = HAL_GetTick() + 1700U;
                pa8_flow = PA8_FLOW_PATH4;
            }
            break;
        case PA8_FLOW_PATH4:
            if ((int32_t)(HAL_GetTick() - pa8_wait_deadline) >= 0)
            {
                final_pe0_hold = 0U;
                suction_target[ucup][2U] = 0.0f;
                suction_target[dcup][2U] = 0.0f;
                pa8_flow = PA8_FLOW_PATH5;
            }
            break;
        case PA8_FLOW_PATH5:
            if (Cup_M3508Reached(0.0f, 10.0f) && Cup_J4310Reached(0.0f))
            {
                gpio_pd3 = 0U;
                pa8_wait_deadline = HAL_GetTick() + 500U;
                pa8_flow = PA8_FLOW_CATCH2_WAIT;
            }
            break;
        case PA8_FLOW_CATCH2_WAIT:
            if ((int32_t)(HAL_GetTick() - pa8_wait_deadline) >= 0)
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 1U; gpio_pd4 = 1U;
                pa8_wait_deadline = HAL_GetTick() + FINAL_BLOCK_PULSE_MS;
                pa8_flow = PA8_FLOW_CATCH2_WAIT2;
            }
            break;
        case PA8_FLOW_CATCH2_WAIT2:
            if ((int32_t)(HAL_GetTick() - pa8_wait_deadline) >= 0)
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 0U; gpio_pd4 = 0U;
                final_pe1_hold = 1U;
                pa8_wait_deadline = HAL_GetTick() + 1000U;
                pa8_flow = PA8_FLOW_CATCH2;
            }
            break;
        case PA8_FLOW_CATCH2:
            if ((int32_t)(HAL_GetTick() - pa8_wait_deadline) >= 0)
            {
                final_pe1_hold = 0U;
                pa8_wait_deadline = HAL_GetTick() + 500U;
                pa8_flow = PA8_FLOW_CATCH3_WAIT;
            }
            break;
        case PA8_FLOW_CATCH3_WAIT:
            if ((int32_t)(HAL_GetTick() - pa8_wait_deadline) >= 0)
            {
                set_target_position(0.0f,0.0f,0.0f);
                pa8_wait_deadline = HAL_GetTick() + 1000U;
                pa8_flow = PA8_FLOW_CATCH3;
            }
            break;
        case PA8_FLOW_CATCH3:
            if ((int32_t)(HAL_GetTick() - pa8_wait_deadline) >= 0)
            {
                path_name = BACK_L2_NEAR;
                pa8_flow = PA8_FLOW_RETURN;
            }
            break;
        case PA8_FLOW_RETURN:
            if (g_final_state.is_path_finish == BACK_L2_NEAR)
            {
                Cup_SetTarget(10.0f, 545.0f, 98.0f, 96.0f);
                pa8_stage = PA8_FIRST_PRESS;
                pa8_flow = PA8_FLOW_IDLE;
                active_key = AUTO_KEY_NONE;
            }
            break;
        default:
            break;
        }
        break;
    default:
        break;
    }
}

static void Final_ProcessPA11(void)
{
    switch (pa11_stage)
    {
    case PA11_FIRST_PRESS:
        {
            uint32_t next_flow;
            bool completed;
            Final_ProcessPAFirstPress(pa11_pressed, (uint32_t)pa11_flow,
                                    &pa11_wait_deadline, &next_flow, &completed);
            if (completed)
                pa11_stage = PA11_SECOND_PRESS;
            pa11_flow = (pa11_flow_e)next_flow;
        }
        break;
    case PA11_SECOND_PRESS:
        switch (pa11_flow)
        {
        case PA11_FLOW_MOTOR1:
            if (Cup_M3508Reached(590.0f, 610.0f))
            {
                Cup_SetTarget(10.0f, 125.0f, 98.0f, 96.0f);
                pa11_flow = PA11_FLOW_HOLD1;
            }
            break;
        case PA11_FLOW_HOLD1:
            if (Cup_Reached(10.0f, 125.0f, 98.0f, 96.0f))
            {
                path_name = GO_L2_FAR;
                pa11_flow = PA11_FLOW_PATH2;
            }
            break;
        case PA11_FLOW_PATH2:
            if (g_final_state.is_path_finish == GO_L2_FAR)
            {
                set_target_position(313.0f,2.0f,9.6f);
                pa11_wait_deadline = HAL_GetTick() + 1000U;
                pa11_flow = PA11_FLOW_PATH3;
            }
            break;
        case PA11_FLOW_PATH3:
            if ((int32_t)(HAL_GetTick() - pa11_wait_deadline) >= 0)
            {
                Cup_SetTarget(10.0f, 545.0f, 98.0f, 96.0f);
                final_pe0_hold = 1U;
                pa11_wait_deadline = HAL_GetTick() + 1600U;
                pa11_flow = PA11_FLOW_PATH4;
            }
            break;
        case PA11_FLOW_PATH4:
            if ((int32_t)(HAL_GetTick() - pa11_wait_deadline) >= 0)
            {
                final_pe0_hold = 0U;
                suction_target[ucup][2U] = 0.0f;
                suction_target[dcup][2U] = 0.0f;
                pa11_flow = PA11_FLOW_PATH5;
            }
            break;
        case PA11_FLOW_PATH5:
            if (Cup_M3508Reached(0.0f, 10.0f) && Cup_J4310Reached(0.0f))
            {
                gpio_pd3 = 0U;
                pa11_wait_deadline = HAL_GetTick() + 500U;
                pa11_flow = PA11_FLOW_CATCH2_WAIT;
            }
            break;
        case PA11_FLOW_CATCH2_WAIT:
            if ((int32_t)(HAL_GetTick() - pa11_wait_deadline) >= 0)
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 1U; gpio_pd4 = 1U;
                pa11_wait_deadline = HAL_GetTick() + FINAL_BLOCK_PULSE_MS;
                pa11_flow = PA11_FLOW_CATCH2_WAIT2;
            }
            break;
        case PA11_FLOW_CATCH2_WAIT2:
            if ((int32_t)(HAL_GetTick() - pa11_wait_deadline) >= 0)
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 0U; gpio_pd4 = 0U;
                final_pe1_hold = 1U;
                pa11_wait_deadline = HAL_GetTick() + 1000U;
                pa11_flow = PA11_FLOW_CATCH2;
            }
            break;
        case PA11_FLOW_CATCH2:
            if ((int32_t)(HAL_GetTick() - pa11_wait_deadline) >= 0)
            {
                final_pe1_hold = 0U;
                pa11_wait_deadline = HAL_GetTick() + 500U;
                pa11_flow = PA11_FLOW_CATCH3_WAIT;
            }
            break;
        case PA11_FLOW_CATCH3_WAIT:
            if ((int32_t)(HAL_GetTick() - pa11_wait_deadline) >= 0)
            {
                set_target_position(0.0f,0.0f,0.0f);
                pa11_wait_deadline = HAL_GetTick() + 1000U;
                pa11_flow = PA11_FLOW_CATCH3;
            }
            break;
        case PA11_FLOW_CATCH3:
            if ((int32_t)(HAL_GetTick() - pa11_wait_deadline) >= 0)
            {
                path_name = BACK_L2_FAR;
                pa11_flow = PA11_FLOW_RETURN;
            }
            break;
        case PA11_FLOW_RETURN:
            if (g_final_state.is_path_finish == BACK_L2_FAR)
            {
                Cup_SetTarget(10.0f, 125.0f, 98.0f, 6.0f);
                suction_target[ucup][2U] = -90.0f;
                pa11_stage = PA11_FIRST_PRESS;
                pa11_flow = PA11_FLOW_IDLE;
                active_key = AUTO_KEY_NONE;
            }
            break;
        default:
            break;
        }
        break;
    default:
        break;
    }
}

static void Final_ProcessPA12(void)
{
    final_first_pressed = pa12_pressed;
    if (final_first_flow_active)
    {
        Final_ProcessFirstFlow();
        if (!final_first_flow_active)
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
            Arm_ApplySinglePosePreserveRotation(ARM_LARM_INDEX, Jarm_pose_pd15[ARM_LARM_INDEX]);
            pa12_flow = PA12_FLOW_PLACE_LEFT2;
        }
        break;
    case PA12_FLOW_PLACE_LEFT2:
        if (Final_SingleArmPoseReached(ARM_LARM_INDEX, Jarm_pose_pd15[ARM_LARM_INDEX]))
        {
            gpio_pd11 = 1U;
            gpio_pd0 = 0U;
            final_first_deadline = HAL_GetTick() + FINAL_PD13_VALVE_PULSE_MS;
            pa12_flow = PA12_FLOW_VALVE_LEFT;
        }
        break;
    case PA12_FLOW_VALVE_LEFT:
        if ((int32_t)(HAL_GetTick() - final_first_deadline) >= 0)
        {
            gpio_pd11 = 0U;
            final_first_deadline = HAL_GetTick() + 200U;
            pa12_flow = PA12_FLOW_RETURN_LEFT;
        }
        break;
    case PA12_FLOW_RETURN_LEFT:
        if ((int32_t)(HAL_GetTick() - final_first_deadline) >= 0)
        {
            Arm_ApplySinglePosePreserveRotation(ARM_LARM_INDEX, arm_pose_pd11[ARM_LARM_INDEX]);
            path_name = L2_F_Tian;
            pa12_flow = PA12_FLOW_PLACE_RIGHT;
        }
        break;
    case PA12_FLOW_PLACE_RIGHT:
        if (g_final_state.is_path_finish == L2_F_Tian)
        {
            Arm_ApplySinglePosePreserveRotation(ARM_RARM_INDEX, Jarm_pose_pd15[ARM_RARM_INDEX]);
            pa12_flow = PA12_FLOW_PLACE_RIGHT2;
        }
        break;
    case PA12_FLOW_PLACE_RIGHT2:
        if (Final_SingleArmPoseReached(ARM_RARM_INDEX, Jarm_pose_pd15[ARM_RARM_INDEX]))
        {
            gpio_pc10 = 1U;
            gpio_pc11 = 0U;
            final_first_deadline = HAL_GetTick() + FINAL_PD13_VALVE_PULSE_MS;
            pa12_flow = PA12_FLOW_VALVE_RIGHT;
        }
        break;
    case PA12_FLOW_VALVE_RIGHT:
        if ((int32_t)(HAL_GetTick() - final_first_deadline) >= 0)
        {
            gpio_pc10 = 0U;
            final_first_deadline = HAL_GetTick() + 200U;
            pa12_flow = PA12_FLOW_RETURN_RIGHT;
        }
        break;
    case PA12_FLOW_RETURN_RIGHT:
        if ((int32_t)(HAL_GetTick() - final_first_deadline) >= 0)
        {
            Arm_ApplySinglePosePreserveRotation(ARM_RARM_INDEX, arm_pose_pd11[ARM_RARM_INDEX]);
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

static void Final_ProcessPD10_1Mode(void)
{
    if (pd10_1_stage == PD10_1_FIRST_PRESS)
    {
        if ((uint32_t)pd10_1_flow <= 6U)
        {
            uint32_t next_flow;
            bool completed;

            Final_ProcessPAFirstPress(pd10_pressed, (uint32_t)pd10_1_flow,
                                      &pa11_wait_deadline, &next_flow, &completed);
            pd10_1_flow = (pd10_1_flow_e)next_flow;
            if (completed)
            {
                pd10_1_stage = PD10_1_SECOND_PRESS;
                pd10_1_flow = PD10_1_FLOW_IDLE;
            }
        }
        return;
    }

    if (pd10_1_flow == PD10_1_FLOW_IDLE)
    {
        if (!pd10_pressed)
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
            pd10_1_wait_deadline = HAL_GetTick() + 500U;
            pd10_1_flow = PD10_1_FLOW_CATCH5;
        }
        break;
    case PD10_1_FLOW_CATCH5:
        if ((int32_t)(HAL_GetTick() - pd10_1_wait_deadline) >= 0)
        {
            gpio_pd3 = 0U;
            pd10_1_wait_deadline = HAL_GetTick() + 500U;
            pd10_1_flow = PD10_1_FLOW_MOTOR2;
        }
        break;
    case PD10_1_FLOW_MOTOR2:
        if ((int32_t)(HAL_GetTick() - pd10_1_wait_deadline) >= 0)
        {
            gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 1U; gpio_pd4 = 1U;
            pd10_1_wait_deadline = HAL_GetTick() + FINAL_BLOCK_PULSE_MS;
            pd10_1_flow = PD10_1_FLOW_HOLD2;
        }
        break;
    case PD10_1_FLOW_HOLD2:
        if ((int32_t)(HAL_GetTick() - pd10_1_wait_deadline) >= 0)
        {
            gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 0U; gpio_pd4 = 0U;
            Cup_SetTarget(10.0f, 125.0f, 8.0f, 6.0f);
            pd10_1_wait_deadline = HAL_GetTick() + 1000U;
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
            pd10_1_wait_deadline = HAL_GetTick() + 500U;
            pd10_1_flow = PD10_1_FLOW_WAIT_L2_DOWN;
        }
        break;
    case PD10_1_FLOW_WAIT_L2_DOWN:
        if ((int32_t)(HAL_GetTick() - pd10_1_wait_deadline) >= 0)
        {
            final_pe0_hold = 1U;
            pd10_1_wait_deadline = HAL_GetTick() + 1500U;
            pd10_1_flow = PD10_1_FLOW_PE0;
        }
        break;
    case PD10_1_FLOW_PE0:
        if ((int32_t)(HAL_GetTick() - pd10_1_wait_deadline) >= 0)
        {
            final_pe0_hold = 0U;
            pd10_1_wait_deadline = HAL_GetTick() + 500U;
            pd10_1_flow = PD10_1_FLOW_PE5;
        }
        break;
    case PD10_1_FLOW_PE5:
        if ((int32_t)(HAL_GetTick() - pd10_1_wait_deadline) >= 0)
        {
            final_pe5_trigger = 1U;
            pd10_1_wait_deadline = HAL_GetTick() + 500U;
            pd10_1_flow = PD10_1_FLOW_BACK;
        }
        break;
    case PD10_1_FLOW_BACK:
        if ((int32_t)(HAL_GetTick() - pd10_1_wait_deadline) >= 0)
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

static void Final_ProcessPD11_1Mode(void)
{
    if (pd11_1_stage == PD11_1_FIRST_PRESS)
    {
        if ((uint32_t)pd11_1_flow <= 6U)
        {
            uint32_t next_flow;
            bool completed;

            Final_ProcessPAFirstPress(pd11_pressed, (uint32_t)pd11_1_flow,
                                      &pd11_wait_deadline, &next_flow, &completed);
            pd11_1_flow = (pd11_1_flow_e)next_flow;
            if (completed)
            {
                pd11_1_stage = PD11_1_SECOND_PRESS;
                pd11_1_flow = PD11_1_FLOW_IDLE;
            }
        }
        return;
    }

    if (pd11_1_flow == PD11_1_FLOW_IDLE)
    {
        if (!pd11_pressed)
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
            pd11_1_wait_deadline = HAL_GetTick() + 500U;
            pd11_1_flow = PD11_1_FLOW_CATCH5;
        }
        break;
    case PD11_1_FLOW_CATCH5:
        if ((int32_t)(HAL_GetTick() - pd11_1_wait_deadline) >= 0)
        {
            gpio_pd3 = 0U;
            pd11_1_wait_deadline = HAL_GetTick() + 500U;
            pd11_1_flow = PD11_1_FLOW_MOTOR2;
        }
        break;
    case PD11_1_FLOW_MOTOR2:
        if ((int32_t)(HAL_GetTick() - pd11_1_wait_deadline) >= 0)
        {
            gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 1U; gpio_pd4 = 1U;
            pd11_1_wait_deadline = HAL_GetTick() + FINAL_BLOCK_PULSE_MS;
            pd11_1_flow = PD11_1_FLOW_HOLD2;
        }
        break;
    case PD11_1_FLOW_HOLD2:
        if ((int32_t)(HAL_GetTick() - pd11_1_wait_deadline) >= 0)
        {
            gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 0U; gpio_pd4 = 0U;
            Cup_SetTarget(10.0f, 125.0f, 188.0f, 186.0f);
            pd11_1_wait_deadline = HAL_GetTick() + 1000U;
            path_name = L2_OPP_L_BACK;
            pd11_1_flow = PD11_1_FLOW_RETURN;
        }
        break;
    case PD11_1_FLOW_RETURN:
        if ((int32_t)(HAL_GetTick() - pd11_1_wait_deadline) >= 0)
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

static void Final_ProcessPA8_1Mode(void)
{

}

static void Final_ProcessPA11_1Mode(void)
{
    static uint8_t pa11_1_stage;

    switch (pa11_1_stage)
    {
    case 0U:
        if (pa11_pressed)
        {
            for (uint8_t arm = ARM_LARM_INDEX; arm <= ARM_RARM_INDEX; ++arm)
            {
                Arm_AutoExitIK(arm);
                Upper_SetArmIKTrajectoryBypass(arm, true);
            }
            Arm_ApplyDualPosePreserveRotation(arm_pose_pd11[ARM_LARM_INDEX],
                                              arm_pose_pd11[ARM_RARM_INDEX]);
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

static void Final_AutoStep(void)
{
    static uint8_t previous_keys[3]; /* 按索引存储的 previous_keys 数据数组 */
    static bool previous_keys_valid;
    static bool previous_pc3_low_mode;
    static bool previous_pc3_low_mode_valid;
    static bool previous_pa6_low_mode;
    static bool previous_pa6_low_mode_valid;
    static uint32_t laser_high_start_tick;
    static bool laser_high_timing;
    uint8_t current_keys[3]; /* 按 CAN 通道和电机索引存储的电流数据 */
    uint8_t pressed_keys[3]; /* pressed_keys.ToUpper() 按键状态 */
    bool laser;
    bool entering_auto_mode;
    bool leaving_auto_mode;
    bool pa6_low_mode;
    bool auto_mode;
    bool pa6_high_mode;

    pa6_low_mode = (g_final_state.remote.switch_state & (1U << 0U)) != 0U;
    auto_mode = pc3_low_mode;
    pa6_high_mode = pc3_low_mode && !pa6_low_mode;
    if (previous_pa6_low_mode_valid && previous_pa6_low_mode != pa6_low_mode)
    {
        pd10_slope_active = false;
        pd10_1_stage = PD10_1_FIRST_PRESS;
        pd10_1_flow = PD10_1_FLOW_IDLE;
        pd11_1_stage = PD11_1_FIRST_PRESS;
        pd11_1_flow = PD11_1_FLOW_IDLE;
        if (active_key == AUTO_KEY_PD10)
            active_key = AUTO_KEY_NONE;
        else if (active_key == AUTO_KEY_PD13 && !pa6_low_mode)
            Final_ResetAllAutoState();
    }
    previous_pa6_low_mode = pa6_low_mode;
    previous_pa6_low_mode_valid = true;
    if (!pa6_high_mode)
        Final_StopCameraIKFollow();
    entering_auto_mode = previous_pc3_low_mode_valid &&
                         !previous_pc3_low_mode && auto_mode;
    leaving_auto_mode = previous_pc3_low_mode_valid &&
                        previous_pc3_low_mode && !auto_mode;
    if (entering_auto_mode)
    {
        Arm_AutoExitIK(ARM_LARM_INDEX);
        Arm_AutoExitIK(ARM_RARM_INDEX);
        Final_ResetAllAutoState();
        previous_keys_valid = false;
        laser_stable_state = false;
        laser_high_start_tick = 0U;
        laser_high_timing = false;
    }

    previous_pc3_low_mode = auto_mode;
    previous_pc3_low_mode_valid = true;

    if (!auto_mode)
    {
        if (leaving_auto_mode)
            Final_ResetAllAutoState();
        if (active_key != AUTO_KEY_NONE || path_name != PATH_STATE_NO ||
            pd11_stage != PD11_FIRST_PRESS || pd11_flow != PD11_FLOW_IDLE ||
            pd12_stage != PD12_FIRST_PRESS || pd12_flow != PD12_FLOW_IDLE ||
            pd13_stage != PD13_FIRST_PRESS || final_auto_selected_arm != ARM_LARM_INDEX ||
            pd14_flow != PD14_FLOW_IDLE || pd15_stage != PD15_FIRST_PRESS ||
            pd15_flow != PD15_FLOW_IDLE ||
            pd11_1_stage != PD11_1_FIRST_PRESS || pd11_1_flow != PD11_1_FLOW_IDLE)
            Final_ResetAllAutoState();
        final_auto_control_lock = 0U;
        previous_keys_valid = false;
        memset(previous_keys, 0, sizeof(previous_keys));
        laser_stable_state = false;
        laser_high_start_tick = 0U;
        laser_high_timing = false;
        pd10_pressed = false;
        pd11_pressed = false;
        pd12_pressed = false;
        pd13_pressed = false;
        pd15_pressed = false;
        laser_rising = false;
        return;
    }

    current_keys[0] = g_final_state.remote.key[0];
    current_keys[1] = g_final_state.remote.key[1];
    current_keys[2] = g_final_state.remote.key[2];

    if (!previous_keys_valid)
    {
        /* 首次采样使用清零基准，避免旧模式按键状态干扰自动模式 */
        previous_keys_valid = true;
        laser_stable_state = false;
        laser_high_start_tick = 0U;
        laser_high_timing = false;
        return;
    }

    for (uint8_t i = 0U; i < 3U; ++i)
        pressed_keys[i] = (uint8_t)(current_keys[i] & (uint8_t)~previous_keys[i]);
    memcpy(previous_keys, current_keys, sizeof(previous_keys));

    pd10_pressed = (pressed_keys[0] & (1U << 0U)) != 0U;
    pd11_pressed = (pressed_keys[0] & (1U << 1U)) != 0U;
    pd12_pressed = (pressed_keys[0] & (1U << 2U)) != 0U;
    pd13_pressed = (pressed_keys[0] & (1U << 3U)) != 0U;
    pd14_pressed = (pressed_keys[0] & (1U << 4U)) != 0U;
    pd15_pressed = (pressed_keys[0] & (1U << 5U)) != 0U;
    pa8_pressed = (pressed_keys[0] & (1U << 6U)) != 0U;
    pa11_pressed = (pressed_keys[0] & (1U << 7U)) != 0U;
    pa12_pressed = (pressed_keys[1] & (1U << 0U)) != 0U;

    if (pd14_flow != PD14_FLOW_IDLE &&
        (pd10_pressed || pd11_pressed || pd12_pressed || pd13_pressed ||
         pd15_pressed || pa8_pressed || pa11_pressed || pa12_pressed))
    {
        pd14_flow = PD14_FLOW_IDLE;
        pd14_yaw_target[ARM_LARM_INDEX] = 0.0f;
        pd14_yaw_target[ARM_RARM_INDEX] = 0.0f;
        pd14_camera_yaw[ARM_LARM_INDEX] = 0.0f;
        pd14_camera_yaw[ARM_RARM_INDEX] = 0.0f;
        pd14_yaw_deferred[ARM_LARM_INDEX] = false;
        pd14_yaw_deferred[ARM_RARM_INDEX] = false;
        if (active_key == AUTO_KEY_PD14)
            active_key = AUTO_KEY_NONE;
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
            laser_rising = true;
            laser_stable_state = true;
        }
    }
    else
    {
        laser_high_timing = false;
        laser_high_start_tick = 0U;
        laser_stable_state = false;
        laser_rising = false;
    }

    if (pd10_pressed)
    {
        if (active_key != AUTO_KEY_NONE && active_key != AUTO_KEY_PD10)
            Final_ResetAllAutoState();
        Final_ResetOtherKeys(AUTO_KEY_PD10);
        active_key = AUTO_KEY_PD10;
    }
    else if (pd11_pressed)
    {
        if (active_key != AUTO_KEY_NONE && active_key != AUTO_KEY_PD11)
            Final_ResetAllAutoState();
        Final_ResetOtherKeys(AUTO_KEY_PD11);
        active_key = AUTO_KEY_PD11;
    }
    else if (pd12_pressed)
    {
        if (active_key != AUTO_KEY_NONE && active_key != AUTO_KEY_PD12)
            Final_ResetAllAutoState();
        Final_ResetOtherKeys(AUTO_KEY_PD12);
        active_key = AUTO_KEY_PD12;
    }
    else if (pd13_pressed && pa6_low_mode)
    {
        if (active_key != AUTO_KEY_NONE && active_key != AUTO_KEY_PD13)
            Final_ResetAllAutoState();
        Final_ResetOtherKeys(AUTO_KEY_PD13);
        pd13_stage = PD13_SECOND_PRESS;
        final_first_flow = FINAL_FIRST_FLOW_IDLE;
        final_first_flow_active = true;
        pd13_flow = PD13_FLOW_IDLE;
        for (uint8_t arm = ARM_LARM_INDEX; arm <= ARM_RARM_INDEX; ++arm)
        {
            Upper_SetArmPD13ReturnTrajectory(arm, false);
            final_arm_return_stage[arm] = 0U;
            final_arm_return_deadline[arm] = 0U;
            final_target_deadline[arm] = 0U;
            final_target_check_armed[arm] = false;
            final_camera_target_valid[arm] = false;
        }
        active_key = AUTO_KEY_PD13;
    }
    else if (pd14_pressed && pa6_low_mode)
    {
        if (active_key != AUTO_KEY_NONE && active_key != AUTO_KEY_PD14)
            Final_ResetAllAutoState();
        Final_ResetOtherKeys(AUTO_KEY_PD14);
        pd10_slope_active = true;
        path_name = GO_TO_SLOPE;
        pd14_flow = PD14_FLOW_PD10_PATH;
        for (uint8_t arm = ARM_LARM_INDEX; arm <= ARM_RARM_INDEX; ++arm)
        {
        }
        pd14_yaw_update_mask = 0U;
        pd14_yaw_deferred[ARM_LARM_INDEX] = false;
        pd14_yaw_deferred[ARM_RARM_INDEX] = false;
        active_key = AUTO_KEY_PD14;
    }
    else if (pd15_pressed)
    {
        if (active_key != AUTO_KEY_NONE && active_key != AUTO_KEY_PD15)
            Final_ResetAllAutoState();
        Final_ResetOtherKeys(AUTO_KEY_PD15);
        active_key = AUTO_KEY_PD15;
    }
    else if (pa8_pressed && pa6_low_mode)
    {
        active_key = AUTO_KEY_PA8;
    }
    else if (pa8_pressed && pa6_high_mode)
    {
        pa8_stage = PA8_FIRST_PRESS;
        if (pa8_1_flow == PA8_1_FLOW_IDLE)
            pa8_1_flow = PA8_1_FLOW_IDLE;
        active_key = AUTO_KEY_PA8;
    }
    else if (pa11_pressed)
    {
        active_key = AUTO_KEY_PA11;
    }
    else if (pa12_pressed && pa6_low_mode)
    {
        if (active_key != AUTO_KEY_NONE && active_key != AUTO_KEY_PA12)
            Final_ResetAllAutoState();
        Final_ResetOtherKeys(AUTO_KEY_PA12);
        final_first_flow = FINAL_FIRST_FLOW_IDLE;
        final_first_flow_active = true;
        pa12_flow = PA12_FLOW_IDLE;
        for (uint8_t arm = ARM_LARM_INDEX; arm <= ARM_RARM_INDEX; ++arm)
        {
            Upper_SetArmPD13ReturnTrajectory(arm, false);
            final_arm_return_stage[arm] = 0U;
            final_arm_return_deadline[arm] = 0U;
            final_target_deadline[arm] = 0U;
            final_target_check_armed[arm] = false;
            final_camera_target_valid[arm] = false;
        }
        active_key = AUTO_KEY_PA12;
    }

    final_auto_control_lock = active_key != AUTO_KEY_NONE ? 1U : 0U;

   switch (active_key)
    {
    case AUTO_KEY_PD10:
        if (pa6_high_mode)
            Final_ProcessPD10_1Mode();
        else
            Final_ProcessPD10();
        break;
    case AUTO_KEY_PD11:
        if (pa6_high_mode)
            Final_ProcessPD11_1Mode();
        else
            Final_ProcessPD11();
        break;
    case AUTO_KEY_PD12:
        Final_ProcessPD12();
        break;
    case AUTO_KEY_PD13:
        Final_ProcessPD13();
        break;
    case AUTO_KEY_PD14:
        Final_ProcessPD14();
        break;
    case AUTO_KEY_PD15:
        Final_ProcessPD15();
        break;
    case AUTO_KEY_PA8:
        if (pa6_high_mode)
            Final_ProcessPA8_1Mode();
        else
            Final_ProcessPA8();
        break;
    case AUTO_KEY_PA11:
        if (pa6_high_mode)
            Final_ProcessPA11_1Mode();
        else
            Final_ProcessPA11();
        break;
    case AUTO_KEY_PA12:
        Final_ProcessPA12();
        break;
    default:
        break;
    }

    if (!pa6_high_mode &&
        (active_key == AUTO_KEY_PA12 && !final_first_flow_active && pa12_flow == PA12_FLOW_IDLE))
        active_key = AUTO_KEY_NONE;

    if (pa6_high_mode)
        Final_UpdateCameraIKTargets();

    if (pd14_first_prepare_stage != 0U || active_key == AUTO_KEY_PD14)
        Final_ProcessPD14();

    final_auto_control_lock = active_key != AUTO_KEY_NONE ? 1U : 0U;
    for (uint8_t pose_arm = 0U; pose_arm < 2U; ++pose_arm)
    {
        if ((pd4_pose_pending & (uint8_t)(1U << pose_arm)) == 0U)
            continue;
        if (pd4_pose_stage[pose_arm] == 1U && Final_SingleArmPoseReached(pose_arm, Jarm_pose_pd13_1[pose_arm]))
        {
            pd4_pose_stage[pose_arm] = 4U;
            pd4_pose_start_tick[pose_arm] = HAL_GetTick();
        }
        else if (pd4_pose_stage[pose_arm] == 4U && (uint32_t)(HAL_GetTick() - pd4_pose_start_tick[pose_arm]) >= 500U)
        {
            Arm_ApplySinglePosePreserveRotation(pose_arm, arm_pose_pd14[pose_arm]);
            if (pose_arm == ARM_RARM_INDEX)
                (void)Arm_ApplyJointTargetDegrees(ARM_RARM_INDEX, ARM_JOINT_ROTATION,
                                                  final_pd13_zero_pose[ARM_RARM_INDEX][ARM_JOINT_ROTATION]);
            pd4_pose_stage[pose_arm] = 2U;
            pd4_pose_start_tick[pose_arm] = HAL_GetTick();
        }
        else if (pd4_pose_stage[pose_arm] == 2U && Final_SingleArmPoseReached(pose_arm, arm_pose_pd14[pose_arm]))
        {
            if (pd14_yaw_deferred[pose_arm])
            {
                (void)Arm_ApplyJointTargetDegrees(pose_arm, ARM_JOINT_ROTATION,
                                                  pd14_camera_yaw[pose_arm] - 180.0f);
                pd14_yaw_deferred[pose_arm] = false;
            }
            pd4_pose_pending &= (uint8_t)~(1U << pose_arm);
            pd4_pose_stage[pose_arm] = 0U;
            pd4_pose_start_tick[pose_arm] = 0U;
        }
    }

    if (pd14_new_stage >= 5U)
    {
        const uint8_t jog_arm = (final_auto_selected_arm != ARM_LARM_INDEX) ? ARM_RARM_INDEX : ARM_LARM_INDEX;
        const bool pd4_edge = (pressed_keys[2] & (uint8_t)(1U << 1U)) != 0U;
        if (pd4_edge && (pd4_pose_pending & (uint8_t)(1U << jog_arm)) == 0U &&
            pd14_new_pd4_stage[jog_arm] == 0U)
        {
            Arm_AutoExitIK(ARM_LARM_INDEX);
            Arm_AutoExitIK(ARM_RARM_INDEX);
            Final_SetArmVacuumPump(ARM_LARM_INDEX);
            Final_SetArmVacuumPump(ARM_RARM_INDEX);
            Arm_ApplyDualPosePreserveRotation(Jarm_pose_pd13_1[ARM_LARM_INDEX],
                                               Jarm_pose_pd13_1[ARM_RARM_INDEX]);
            pd4_pose_pending = (uint8_t)((1U << ARM_LARM_INDEX) | (1U << ARM_RARM_INDEX));
            for (uint8_t arm = ARM_LARM_INDEX; arm <= ARM_RARM_INDEX; ++arm)
            {
                pd4_pose_stage[arm] = 1U;
                pd4_pose_start_tick[arm] = HAL_GetTick();
                pd14_new_pd4_stage[arm] = 1U;
            }
        }
    }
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
  
