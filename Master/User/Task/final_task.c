#include "final_task.h"
#include "../Communication/guangdian.h"
#include <math.h>
#include <string.h>
#include "arm_task.h"
#include "chassis_task.h"
#include "cup_task.h"
#include "status_task.h"

/* PA11/PA12：选中机械臂“根部旋转”的两个目标角（第一次按下 / 第二次按下）
 * 关节选 ARM_JOINT_ROTATION：手动模式下 PA11 控制的就是它（行程 -90~180），
 * 而根部关节 ARM_JOINT_ROOT 只有 ±100，180° 会被钳位成 100°。
 * 若确实要转 ROOT 关节，把 FINAL_ROOT_ROTATE_JOINT 改成 ARM_JOINT_ROOT。 */
#define FINAL_ROOT_ROTATE_JOINT    ARM_JOINT_ROTATION
#define FINAL_PA11_ROOT_FIRST_DEG  180.0f
#define FINAL_PA11_ROOT_SECOND_DEG 0.0f
#define FINAL_PA12_ROOT_FIRST_DEG  90.0f
#define FINAL_PA12_ROOT_SECOND_DEG (-90.0f)

/* PD4 连按两次的判定窗口：窗口内第二次按下 = 执行 arm_pose_pd14 */
#define FINAL_PD4_DOUBLE_PRESS_MS  400U

send_to_final_t g_final_state;
volatile uint8_t final_depth_block_detected = 1U;
volatile uint8_t final_chassis_approach_active = 0U;
volatile uint8_t final_auto_control_lock = 0U;

volatile float Jarm_pose_pd15[2][ARM_JOINT_COUNT] = {{30.0f, 70.0f, 61.57f, 82.09f, 0.0f},
                                                    {30.0f, 70.0f, 68.0f, 43.0f, 0.0f}};

volatile pd11_stage_e pd11_stage = PD11_FIRST_PRESS;
volatile pd12_stage_e pd12_stage = PD12_FIRST_PRESS;
volatile pd13_stage_e pd13_stage = PD13_FIRST_PRESS;
volatile pd15_stage_e pd15_stage = PD15_FIRST_PRESS;
volatile pd11_flow_e pd11_flow = PD11_FLOW_IDLE;
volatile pd12_flow_e pd12_flow = PD12_FLOW_IDLE;
volatile pd15_flow_e pd15_flow = PD15_FLOW_IDLE;
volatile pd13_flow_e pd13_flow = PD13_FLOW_IDLE;
volatile pd14_flow_e pd14_flow = PD14_FLOW_IDLE;
static uint32_t pd11_wait_deadline;
static uint32_t pd12_wait_deadline;
static uint32_t pd15_wait_deadline;
static uint32_t pd15_rotation_deadline;
static bool pd15_rotation_pending;
volatile uint8_t active_key = AUTO_KEY_NONE;
/* 自动模式下 PA8 选中的机械臂：0=左臂（默认），1=右臂；PA8/PA11/PA12 之间互不重置 */
volatile uint8_t final_auto_selected_arm = ARM_LARM_INDEX;
static uint8_t pa11_root_stage; /* 0：下一次按下 180°，1：下一次按下 0° */
static uint8_t pa12_root_stage; /* 0：下一次按下 90°，1：下一次按下 -90° */
static uint8_t pd13_ik_armed;        /* PD13 第一次按下后，等双臂到位再进自动 IK */
static uint8_t final_auto_ik_active; /* 双臂已进入自动 IK 点动模式 */
static uint8_t pd4_pose_pending;     /* bit0/bit1：该臂 PD4 双击位姿执行中 */
static uint32_t pd4_last_press_tick[2];
static bool pd10_pressed;
static bool pd11_pressed;
static bool pd12_pressed;
static bool pd13_pressed;
static bool pd14_pressed;
static bool pd15_pressed;
static bool pa8_pressed;
static bool pa11_pressed;
static bool pa12_pressed;
static bool pd10_slope_active;
static bool laser_rising;
static bool laser_stable_state;

static bool Final_CupM2006Reached(float upper, float lower, float uy, float dy)
{
    return 
           fabsf(suction_feedback_angle[ucup][0U] - upper) <= 5.0f &&
           fabsf(suction_feedback_angle[dcup][0U] - lower) <= 5.0f &&
           fabsf(suction_feedback_angle[ucup][1U] - uy) <= 5.0f &&
           fabsf(suction_feedback_angle[dcup][1U] - dy) <= 5.0f;
}

static bool Final_CupM3508Reached(float target)
{
    return fabsf(suction_feedback_angle[dcup][2U] - target) <= 10.0f;
}

static bool Final_CupJ4310Reached(float target)
{
    return fabsf(suction_feedback_angle[ucup][2U] - target) <= 5.0f;
}

static bool Final_ArmPoseReached(const volatile float left_pose[ARM_JOINT_COUNT],
                                 const volatile float right_pose[ARM_JOINT_COUNT])
{
    for (uint8_t arm = 0U; arm < 2U; ++arm)
    {
        const volatile float *pose = arm == ARM_LARM_INDEX ? left_pose : right_pose;
        for (uint8_t joint = ARM_JOINT_ROOT; joint < ARM_JOINT_COUNT; ++joint)
        {
            if (fabsf(arm_feedback_angle[arm][joint] - pose[joint]) > 1.0f)
                return false;
        }
    }
    return true;
}

static bool Final_ArmPoseReached5(const volatile float left_pose[ARM_JOINT_COUNT],
                                  const volatile float right_pose[ARM_JOINT_COUNT])
{
    for (uint8_t arm = 0U; arm < 2U; ++arm)
    {
        const volatile float *pose = arm == ARM_LARM_INDEX ? left_pose : right_pose;
        for (uint8_t joint = ARM_JOINT_ROOT; joint < ARM_JOINT_COUNT; ++joint)
            if (fabsf(arm_feedback_angle[arm][joint] - pose[joint]) > 5.0f)
                return false;
    }
    return true;
}

static bool Final_SingleArmPoseReached5(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT])
{
    for (uint8_t joint = ARM_JOINT_ROOT; joint < ARM_JOINT_COUNT; ++joint)
        if (fabsf(arm_feedback_angle[arm][joint] - pose[joint]) > 5.0f)
            return false;
    return true;
}

static void Final_ResetAllAutoState(void)
{
    path_name = PATH_STATE_NO;
    final_chassis_approach_active = 0U;
    pd11_stage = PD11_FIRST_PRESS;
    pd12_stage = PD12_FIRST_PRESS;
    pd15_stage = PD15_FIRST_PRESS;
    pd13_flow = PD13_FLOW_IDLE;
    pd14_flow = PD14_FLOW_IDLE;
    pd11_flow = PD11_FLOW_IDLE;
    pd12_flow = PD12_FLOW_IDLE;
    pd15_flow = PD15_FLOW_IDLE;
    pd15_rotation_pending = false;
    pd13_stage = PD13_FIRST_PRESS;
    pd14_flow = PD14_FLOW_IDLE;
    final_auto_selected_arm = ARM_LARM_INDEX;
    pa11_root_stage = 0U;
    pa12_root_stage = 0U;
    active_key = AUTO_KEY_NONE;
    pd10_slope_active = false;
    Arm_AutoExitIK(ARM_LARM_INDEX);
    Arm_AutoExitIK(ARM_RARM_INDEX);
    pd13_ik_armed = 0U;
    final_auto_ik_active = 0U;
    pd4_pose_pending = 0U;
    pd4_last_press_tick[0] = 0U;
    pd4_last_press_tick[1] = 0U;
}

static void Final_ResetOtherKeys(uint8_t key)
{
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
    if (key != AUTO_KEY_PD15)
    {
        pd15_stage = PD15_FIRST_PRESS;
        pd15_flow = PD15_FLOW_IDLE;
    }
    if (key != AUTO_KEY_PD10)
        pd10_slope_active = false;
    if (key != AUTO_KEY_PD13)
    {
        pd13_stage = PD13_FIRST_PRESS;
        pd13_flow = PD13_FLOW_IDLE;
    }
    if (key != AUTO_KEY_PD14)
        pd14_flow = PD14_FLOW_IDLE;
}
static void Final_ProcessPD10Slope(void)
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

/* PA11/PA12：只旋转当前选中机械臂的根部旋转关节（不动其它关节，也不改控制模式） */
static void Final_ApplySelectedArmRoot(float degrees)
{
    uint8_t arm = (final_auto_selected_arm != ARM_LARM_INDEX) ? ARM_RARM_INDEX : ARM_LARM_INDEX;
    (void)Arm_ApplyJointTargetDegrees(arm, FINAL_ROOT_ROTATE_JOINT, degrees);
}

/* 自动 IK 点动用的末端轴位掩码：PD3=X-，PD6=X+，PD7=Y+，PD5=Y-，PD4=Z- */
static void Final_ProcessAutoJog(uint8_t arm, uint8_t keys)
{
    uint8_t positive_axes = 0U;
    uint8_t negative_axes = 0U;
    if ((keys & (uint8_t)(1U << 3U)) != 0U) positive_axes |= (uint8_t)(1U << 0U); /* PD6：X 增大 */
    if ((keys & (uint8_t)(1U << 0U)) != 0U) negative_axes |= (uint8_t)(1U << 0U); /* PD3：X 减小 */
    if ((keys & (uint8_t)(1U << 4U)) != 0U) positive_axes |= (uint8_t)(1U << 1U); /* PD7：Y 增大 */
    if ((keys & (uint8_t)(1U << 2U)) != 0U) negative_axes |= (uint8_t)(1U << 1U); /* PD5：Y 减小 */
    if ((keys & (uint8_t)(1U << 1U)) != 0U) negative_axes |= (uint8_t)(1U << 2U); /* PD4：Z 减小 */
    Arm_AutoSetIKJog(arm, positive_axes, negative_axes);
}

/* PD4：对应机械臂真空泵开、真空电磁阀关（松开后保持） */
static void Final_SetArmVacuumPump(uint8_t arm)
{
    if (arm == ARM_LARM_INDEX)
    {
        gpio_pd0 = 1U;  /* 左臂真空泵 */
        gpio_pd11 = 0U; /* 左臂真空电磁阀 */
    }
    else
    {
        gpio_pc11 = 1U; /* 右臂真空泵 */
        gpio_pc10 = 0U; /* 右臂真空电磁阀 */
    }
}

static void Final_ProcessPD13(void)
{
    switch (pd13_flow)
    {
    case PD13_FLOW_IDLE:
        if (pd13_pressed)
            pd13_flow = PD13_FLOW_PREPARE;
        break;
    case PD13_FLOW_PREPARE:
        Arm_ApplyDualPose(arm_pose_pd14[ARM_LARM_INDEX], arm_pose_pd14[ARM_RARM_INDEX]);
        if (Final_ArmPoseReached5(arm_pose_pd14[ARM_LARM_INDEX], arm_pose_pd14[ARM_RARM_INDEX]))
        {
            path_name = TO_NEAR_L1_PRIVATE_SKY_BLOCK;
            pd13_flow = PD13_FLOW_PATH;
        }
        break;
    case PD13_FLOW_PATH:
        if (g_final_state.is_path_finish == TO_NEAR_L1_PRIVATE_SKY_BLOCK)
        {
            Arm_ApplySinglePose(ARM_RARM_INDEX, Jarm_pose_pd15[ARM_RARM_INDEX]);
            pd13_flow = PD13_FLOW_PLACE;
        }
        break;
    case PD13_FLOW_PLACE:
        if (Final_SingleArmPoseReached5(ARM_RARM_INDEX, Jarm_pose_pd15[ARM_RARM_INDEX]))
        {
            Status_SetManualRightOutput(1U);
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
    case PD14_FLOW_IDLE:
        if (pd14_pressed)
        {
            pd14_flow = PD14_FLOW_PREPARE;
        }
        break;
    case PD14_FLOW_PREPARE:
        Arm_ApplyDualPose(arm_pose_pd14[ARM_LARM_INDEX], arm_pose_pd14[ARM_RARM_INDEX]);
        if (Final_ArmPoseReached5(arm_pose_pd14[ARM_LARM_INDEX], arm_pose_pd14[ARM_RARM_INDEX]))
        {
            path_name = TO_NEAR_L1_PUBLIC_SKY_BLOCK;
            pd14_flow = PD14_FLOW_PATH;
        }
        break;
    case PD14_FLOW_PATH:
        if (g_final_state.is_path_finish == TO_NEAR_L1_PUBLIC_SKY_BLOCK)
        {
            Arm_ApplySinglePose(ARM_LARM_INDEX, arm_pose_pd15[ARM_LARM_INDEX]);
            pd14_flow = PD14_FLOW_PLACE;
        }
        break;
    case PD14_FLOW_PLACE:
        if (Final_SingleArmPoseReached5(ARM_LARM_INDEX, arm_pose_pd15[ARM_LARM_INDEX]))
        {
            gpio_pd5 = 1U;
            pd14_flow = PD14_FLOW_IDLE;
            active_key = AUTO_KEY_NONE;
        }
        break;
    default:
        pd14_flow = PD14_FLOW_IDLE;
        break;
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
            if (pd11_pressed)
            {
                suction_target[dcup][2U] = 0.0f;
                pd11_flow = PD11_FLOW_PATH1;
            }
            break;
        case PD11_FLOW_PATH1:
            if (path_name == PATH_STATE_NO)
            {
                Cup_ResetAction();
                Cup_SetTarget(5.0f, 545.0f, 95.0f, 100.0f);
                gpio_pd7 = 1U; gpio_pb6 = 1U; gpio_pb7 = 0U; gpio_pd4 = 0U; gpio_pd3 = 0U;
                pd11_flow = PD11_FLOW_PREPARE1;
            }
            break;
        case PD11_FLOW_PREPARE1:
            if (Final_CupM2006Reached(5.0f, 545.0f, 95.0f, 100.0f))
            {
                    stp23l_state = 0U;
                    pd11_flow = PD11_FLOW_CATCH1;
            }
            break;
        case PD11_FLOW_CATCH1:
            Cup_ServiceLFirstCatchStp23l();
            pd11_flow = PD11_FLOW_WAIT_SECOND;
            break;
        case PD11_FLOW_WAIT_SECOND:
            if (pd11_pressed)
            {
                suction_target[ucup][2U] = 78.0f;
                gpio_pd3 = 1U;
                pd11_wait_deadline = HAL_GetTick() + 100U;
                pd11_flow = PD11_FLOW_WAIT_SECOND2;
            }
            break;
        case PD11_FLOW_WAIT_SECOND2:
            if ((int32_t)(HAL_GetTick() - pd11_wait_deadline) >= 0)
            {
                pd11_stage = PD11_SECOND_PRESS;
                suction_target[dcup][2U] = 830.0f;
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
            if (Final_CupM3508Reached(830.0f))
            {
                Cup_SetTarget(5.0f, 125.0f, 95.0f, 100.0f);
                pd11_flow = PD11_FLOW_WAIT_SECOND_CUP;
            }
            break;
        case PD11_FLOW_WAIT_SECOND_CUP:
            if (Final_CupM2006Reached(5.0f, 125.0f, 95.0f, 100.0f))
            {
                path_name = TO_NEAR_L1_PUBLIC_BIG_BLOCK;
                pd11_flow = PD11_FLOW_PATH2;
            }
            break;
        case PD11_FLOW_PATH2:
            if (g_final_state.is_path_finish == TO_NEAR_L1_PUBLIC_BIG_BLOCK)
            {
                suction_target[dcup][2U] = 300.0f;
                pd11_flow = PD11_FLOW_CATCH2;
            }
            break;
        case PD11_FLOW_CATCH2:
            if (Final_CupM3508Reached(300.0f))
            {
                suction_target[ucup][2U] = 0.0f;
                pd11_flow = PD11_FLOW_CATCH3;
            }
            break;
        case PD11_FLOW_CATCH3:
            if (Final_CupJ4310Reached(0.0f))
            {
                Cup_SetTarget(185.0f, 730.0f, 5.0f, 10.0f);
                pd11_flow = PD11_FLOW_CATCH4;
            }
            break;
        case PD11_FLOW_CATCH4:
            if (Final_CupM2006Reached(185.0f, 730.0f, 5.0f, 10.0f))
            {
                suction_target[dcup][2U] = 0.0f;
                gpio_pd3 = 0U;
                pd11_flow = PD11_FLOW_MOTOR2;
            }
            break;
        case PD11_FLOW_MOTOR2:
            if (Final_CupM3508Reached(0.0f))
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 1U; gpio_pd4 = 1U;
                pd11_wait_deadline = HAL_GetTick() + 100U;
                pd11_flow = PD11_FLOW_HOLD2;
            }
            break;
        case PD11_FLOW_HOLD2:
            if ((int32_t)(HAL_GetTick() - pd11_wait_deadline) >= 0)
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 0U; gpio_pd4 = 0U;
                Cup_SetTarget(5.0f, 125.0f, 5.0f, 10.0f);
                path_name = BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF;
                pd11_flow = PD11_FLOW_RETURN;
            }
            break;
        // case PD11_FLOW_RETURN_PREPARE:
        //     if (Final_CupM2006Reached(5.0f, 125.0f, 95.0f, 100.0f))
        //     {
        //         path_name = BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF;
        //         pd11_flow = PD11_FLOW_RETURN;
        //     }
        //     break;
        case PD11_FLOW_RETURN:
            if (g_final_state.is_path_finish == BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF)
            {
                Cup_SetTarget(5.0f, 545.0f, 95.0f, 100.0f);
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
                Cup_SetTarget(5.0f, 545.0f, 95.0f, 100.0f);
                gpio_pd7 = 1U; gpio_pb6 = 1U; gpio_pb7 = 0U; gpio_pd4 = 0U; gpio_pd3 = 0U;
                pd12_flow = PD12_FLOW_PREPARE1;
            }
            break;
        case PD12_FLOW_PREPARE1:
            if (Final_CupM2006Reached(5.0f, 545.0f, 95.0f, 100.0f))
            {
                stp23l_state = 0U;
                pd12_flow = PD12_FLOW_CATCH1;
            }
            break;
        case PD12_FLOW_CATCH1:
            Cup_ServiceLFirstCatchStp23l();
            pd12_flow = PD12_FLOW_WAIT_SECOND;
            break;
        case PD12_FLOW_WAIT_SECOND:
            if (pd12_pressed)
            {
                suction_target[ucup][2U] = 78.0f;
                gpio_pd3 = 1U;
                pd12_wait_deadline = HAL_GetTick() + 100U;
                pd12_flow = PD12_FLOW_WAIT_SECOND2;
            }
            break;
        case PD12_FLOW_WAIT_SECOND2:
            if ((int32_t)(HAL_GetTick() - pd12_wait_deadline) >= 0)
            {
                pd12_stage = PD12_SECOND_PRESS;
                suction_target[dcup][2U] = 830.0f;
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
            if (Final_CupM3508Reached(830.0f))
            {
                Cup_SetTarget(5.0f, 850.0f, 95.0f, 190.0f);
                pd12_flow = PD12_FLOW_WAIT_SECOND_CUP;
            }
            break;
        case PD12_FLOW_WAIT_SECOND_CUP:
            if (Final_CupM2006Reached(5.0f, 850.0f, 95.0f, 190.0f))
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
            if (Final_CupM3508Reached(0.0f))
            {
                suction_target[ucup][2U] = 0.0f;
                pd12_flow = PD12_FLOW_CATCH3;
            }
            break;
        case PD12_FLOW_CATCH3:
            if (Final_CupJ4310Reached(0.0f))
            {
                Cup_SetTarget(305.0f, 850.0f, 185.0f, 190.0f);
                pd12_flow = PD12_FLOW_CATCH4;
            }
            break;
        case PD12_FLOW_CATCH4:
            if (Final_CupM2006Reached(305.0f, 850.0f, 185.0f, 190.0f))
            {
                gpio_pd3 = 0U;
                pd12_flow = PD12_FLOW_MOTOR2;
            }
            break;
        case PD12_FLOW_MOTOR2:
            if (Final_CupM3508Reached(0.0f))
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 1U; gpio_pd4 = 1U;
                pd12_wait_deadline = HAL_GetTick() + 100U;
                pd12_flow = PD12_FLOW_HOLD2;
            }
            break;
        case PD12_FLOW_HOLD2:
            if ((int32_t)(HAL_GetTick() - pd12_wait_deadline) >= 0)
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 0U; gpio_pd4 = 0U;
                Cup_SetTarget(5.0f, 125.0f, 185.0f, 190.0f);
                suction_target[dcup][2U] = 78.0f;
                path_name = BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF;
                pd12_flow = PD12_FLOW_RETURN;
            }
            break;
        // case PD12_FLOW_RETURN_PREPARE:
        //     if (Final_CupM2006Reached(5.0f, 125.0f, 95.0f, 100.0f))
        //     {
        //         path_name = BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF;
        //         pd12_flow = PD12_FLOW_RETURN;
        //     }
        //     break;
        case PD12_FLOW_RETURN:
            if (g_final_state.is_path_finish == BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF)
            {
                Cup_SetTarget(5.0f, 5.0f, 95.0f, 10.0f);
                suction_target[ucup][2U] = 78.0f;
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

static void Final_ProcessPD15(void)
{
    switch (pd15_stage)
    {
    case PD15_FIRST_PRESS:
        switch (pd15_flow)
        {
        case PD15_FLOW_IDLE:
            if (pd15_pressed)
            {
                path_name = BACK_TO_HANDOFF_THEN_BALL_PICKUP;
                pd15_flow = PD15_FLOW_PATH1;
            }
            break;
        case PD15_FLOW_PATH1:
            if (g_final_state.is_path_finish == BACK_TO_HANDOFF_THEN_BALL_PICKUP)
            {
                Arm_ApplyDualPosePreserveRotation(xarm_pose_pd15[ARM_LARM_INDEX], xarm_pose_pd15[ARM_RARM_INDEX]);
                pd15_rotation_deadline = HAL_GetTick() + 200U;
                pd15_rotation_pending = true;
                pd15_flow = PD15_FLOW_ARM1;
            }
            break;
        case PD15_FLOW_ARM1:
            if (pd15_rotation_pending &&
                (int32_t)(HAL_GetTick() - pd15_rotation_deadline) >= 0)
            {
                Arm_ApplyDualPoseRotation(xarm_pose_pd15[ARM_LARM_INDEX][ARM_JOINT_ROTATION],
                                          xarm_pose_pd15[ARM_RARM_INDEX][ARM_JOINT_ROTATION]);
                pd15_rotation_pending = false;
            }
            if (Final_ArmPoseReached(xarm_pose_pd15[ARM_LARM_INDEX], xarm_pose_pd15[ARM_RARM_INDEX]) && laser_rising)
            {
                laser_rising = false;
                pd15_wait_deadline = HAL_GetTick() + 500U;
                pd15_flow = PD15_FLOW_LASER_DELAY;
            }
            break;
        case PD15_FLOW_LASER_DELAY:
            if ((int32_t)(HAL_GetTick() - pd15_wait_deadline) >= 0)
            {
                Arm_ApplyDualPose(xarm_pose_pd15_1[ARM_LARM_INDEX], xarm_pose_pd15_1[ARM_RARM_INDEX]);
                path_name = TO_FIVE_COLOR_STONE_L2_PREP_POINT;
                pd15_flow = PD15_FLOW_PATH2;
            }
            break;
        case PD15_FLOW_PATH2:
            if (g_final_state.is_path_finish == TO_FIVE_COLOR_STONE_L2_PREP_POINT)
            {
                pd15_stage = PD15_SECOND_PRESS;
                pd15_flow = PD15_FLOW_IDLE;
                active_key = AUTO_KEY_NONE;
            }
            break;
        default:
            break;
        }
        break;

    case PD15_SECOND_PRESS:
        switch (pd15_flow)
        {
        case PD15_FLOW_IDLE:
            if (pd15_pressed &&
                g_final_state.is_path_finish == SHANG_L2)
            {
                Arm_ApplyDualPose(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]);
                path_name = TO_FIVE_COLOR_STONE_PLACE;
                pd15_flow = PD15_FLOW_ARM_PREPARE;
                active_key = AUTO_KEY_PD15;
            }
            break;
        case PD15_FLOW_ARM_PREPARE:
            if (Final_ArmPoseReached(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]))
            {
                Arm_ApplyDualPose(xarm_pose_pd13_1[ARM_LARM_INDEX], xarm_pose_pd13_1[ARM_RARM_INDEX]);
                gpio_pd5 = 1U;
                pd15_flow = PD15_FLOW_ARM1_PLACE;
            }
            break;
        case PD15_FLOW_ARM1_PLACE:
            if (Final_ArmPoseReached(xarm_pose_pd13_1[ARM_LARM_INDEX], xarm_pose_pd13_1[ARM_RARM_INDEX]))
            {
                pd15_wait_deadline = HAL_GetTick() + 500U;
                pd15_flow = PD15_FLOW_PLACE_DELAY;
            }
            break;
        case PD15_FLOW_PLACE_DELAY:
            if ((int32_t)(HAL_GetTick() - pd15_wait_deadline) >= 0)
            {
                gpio_pd5 = 0U;
                Arm_ApplyDualPose(xarm_pose_pd13_2[ARM_LARM_INDEX], xarm_pose_pd13_2[ARM_RARM_INDEX]);
                pd15_flow = PD15_FLOW_ARM2_PLACE;
            }
            break;
        case PD15_FLOW_ARM2_PLACE:
            if (Final_ArmPoseReached(xarm_pose_pd13_2[ARM_LARM_INDEX], xarm_pose_pd13_2[ARM_RARM_INDEX]))
            {
                Arm_ApplyDualPose(xarm_pose_pd13_3[ARM_LARM_INDEX], xarm_pose_pd13_3[ARM_RARM_INDEX]);
                pd15_flow = PD15_FLOW_ARM3_PLACE;
            }
            break;
        case PD15_FLOW_ARM3_PLACE:
            if (Final_ArmPoseReached(xarm_pose_pd13_3[ARM_LARM_INDEX], xarm_pose_pd13_3[ARM_RARM_INDEX]))
            {
                Arm_ApplyDualPose(xarm_pose_pd13_4[ARM_LARM_INDEX], xarm_pose_pd13_4[ARM_RARM_INDEX]);
                pd15_flow = PD15_FLOW_PLACE_PATH;
            }
            break;
        case PD15_FLOW_PLACE_PATH:
            if (g_final_state.is_path_finish == TO_FIVE_COLOR_STONE_PLACE)
            {
                gpio_pd5 = 1U;
                pd15_flow = PD15_FLOW_DONE;
                active_key = AUTO_KEY_NONE;
            }
            break;
        case PD15_FLOW_DONE:
            break;
        default:
            break;
        }
        break;
    default:
        break;
    }
}

static void Final_AutoStep(void)
{
    static uint8_t previous_keys[3];
    static bool previous_keys_valid;
    static bool previous_laser;
    static bool previous_pc3;
    static bool previous_pc3_valid;

    static bool laser_candidate;
    static uint8_t laser_count;
    uint8_t current_keys[3];
    uint8_t pressed_keys[3];
    bool laser;

    if (previous_pc3_valid && !previous_pc3 && PC3 != 0U)
    {
        suction_target[ucup][0U] = 5.0f;
        suction_target[ucup][1U] = 5.0f;

        /* Re-arm automatic input whenever PC3 enters automatic mode again. */
        Final_ResetAllAutoState();
        /* 下一个 tick 只重建边沿基线，不把当前按住的键当成新按下 */
        previous_keys_valid = false;
        previous_laser = WUSESHI_JIGUANG;
        laser_stable_state = WUSESHI_JIGUANG;
        laser_candidate = WUSESHI_JIGUANG;
        laser_count = 1U;
    }
    previous_pc3 = PC3 != 0U;
    previous_pc3_valid = true;
    if (PC3 == 0U)
    {
        if (active_key != AUTO_KEY_NONE || path_name != PATH_STATE_NO ||
            pd11_stage != PD11_FIRST_PRESS || pd11_flow != PD11_FLOW_IDLE ||
            pd12_stage != PD12_FIRST_PRESS || pd12_flow != PD12_FLOW_IDLE ||
            pd13_stage != PD13_FIRST_PRESS || final_auto_selected_arm != ARM_LARM_INDEX ||
            pd13_ik_armed != 0U || final_auto_ik_active != 0U || pd4_pose_pending != 0U ||
            pd15_stage != PD15_FIRST_PRESS || pd15_flow != PD15_FLOW_IDLE)
            Final_ResetAllAutoState();
        final_auto_control_lock = 0U;
        previous_keys_valid = false;
        previous_laser = false;
        laser_stable_state = false;
        laser_candidate = false;
        laser_count = 0U;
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
        memcpy(previous_keys, current_keys, sizeof(previous_keys));
        previous_keys_valid = true;
        previous_laser = WUSESHI_JIGUANG;
        laser_stable_state = WUSESHI_JIGUANG;
        laser_candidate = WUSESHI_JIGUANG;
        laser_count = 1U;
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
    laser = WUSESHI_JIGUANG;
    if (laser != laser_candidate)
    {
        laser_candidate = laser;
        laser_count = 1U;
    }
    else if (laser_count < 3U)
    {
        laser_count++;
    }
    if (laser_count >= 3U && laser_stable_state != laser_candidate)
    {
        laser_rising = !laser_stable_state && laser_candidate;
        laser_stable_state = laser_candidate;
    }

    /* 除了 PD3~PD7 点动，任何一个原来走位姿的键被按下都要先退出 IK，
     * 否则逆解会每周期覆写 arm_target，把位姿流程顶掉 */
    if ((final_auto_ik_active != 0U || pd13_ik_armed != 0U || pd4_pose_pending != 0U) &&
        (pd10_pressed || pd11_pressed || pd12_pressed || pd14_pressed || pd15_pressed))
    {
        Arm_AutoExitIK(ARM_LARM_INDEX);
        Arm_AutoExitIK(ARM_RARM_INDEX);
        final_auto_ik_active = 0U;
        pd13_ik_armed = 0U;
        pd4_pose_pending = 0U;
    }

    if (pd13_pressed)
    {
        if (active_key != AUTO_KEY_NONE && active_key != AUTO_KEY_PD13)
            Final_ResetAllAutoState();
        Final_ResetOtherKeys(AUTO_KEY_PD13);
        if (pd13_stage == PD13_FIRST_PRESS)
        {
            /* 第一次按下：两个臂同时响应 arm_pose_pd15，到位后再进 IK 点动模式 */
            pd13_stage = PD13_SECOND_PRESS;
            pd13_flow = PD13_FLOW_IDLE;
            Arm_AutoExitIK(ARM_LARM_INDEX);
            Arm_AutoExitIK(ARM_RARM_INDEX);
            final_auto_ik_active = 0U;
            pd4_pose_pending = 0U;
            Arm_ApplyDualPose(arm_pose_pd15[ARM_LARM_INDEX], arm_pose_pd15[ARM_RARM_INDEX]);
            pd13_ik_armed = 1U;
            active_key = AUTO_KEY_NONE;
        }
        else
        {
            /* 第二次按下：恢复原来的 PD13 流程，先退出 IK */
            Arm_AutoExitIK(ARM_LARM_INDEX);
            Arm_AutoExitIK(ARM_RARM_INDEX);
            pd13_ik_armed = 0U;
            final_auto_ik_active = 0U;
            pd13_flow = PD13_FLOW_PREPARE;
            active_key = AUTO_KEY_PD13;
        }
    }
    else if (pd14_pressed)
    {
        if (active_key != AUTO_KEY_NONE && active_key != AUTO_KEY_PD14)
            Final_ResetAllAutoState();
        Final_ResetOtherKeys(AUTO_KEY_PD14);
        pd14_flow = PD14_FLOW_PREPARE;
        active_key = AUTO_KEY_PD14;
    }
    else if (pa8_pressed)
    {
        /* PA8：切换左右选中的机械臂（默认左臂），只影响 PA11/PA12 等按键作用在哪条臂上 */
        final_auto_selected_arm = (final_auto_selected_arm == ARM_LARM_INDEX) ? ARM_RARM_INDEX : ARM_LARM_INDEX;
    }
    else if (pa11_pressed)
    {
        /* PA11：选中机械臂根部旋转，第一次 80°，第二次 0° */
        Final_ApplySelectedArmRoot(pa11_root_stage == 0U ? FINAL_PA11_ROOT_FIRST_DEG : FINAL_PA11_ROOT_SECOND_DEG);
        pa11_root_stage ^= 1U;
    }
    else if (pa12_pressed)
    {
        /* PA12：选中机械臂根部旋转，第一次 90°，第二次 -90° */
        Final_ApplySelectedArmRoot(pa12_root_stage == 0U ? FINAL_PA12_ROOT_FIRST_DEG : FINAL_PA12_ROOT_SECOND_DEG);
        pa12_root_stage ^= 1U;
    }
    else if (pd10_pressed)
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
    else if (pd15_pressed)
    {
        if (active_key != AUTO_KEY_NONE && active_key != AUTO_KEY_PD15)
            Final_ResetAllAutoState();
        Final_ResetOtherKeys(AUTO_KEY_PD15);
        active_key = AUTO_KEY_PD15;
    }

    final_auto_control_lock = active_key != AUTO_KEY_NONE ? 1U : 0U;

   switch (active_key)
    {
    case AUTO_KEY_PD10:
        Final_ProcessPD10Slope();
        break;
    case AUTO_KEY_PD11:
        Final_ProcessPD11();
        break;
    case AUTO_KEY_PD12:
        Final_ProcessPD12();
        break;
    case AUTO_KEY_PD15:
        Final_ProcessPD15();
        break;
    case AUTO_KEY_PD13:
        Final_ProcessPD13();
        break;
    case AUTO_KEY_PD14:
        Final_ProcessPD14();
        break;
    default:
        break;
    }

    /* PD13 第一次按下：两条臂都到位之后再进入 IK（当前末端坐标 + a4 垂直于地面） */
    if (pd13_ik_armed != 0U &&
        Final_ArmPoseReached5(arm_pose_pd15[ARM_LARM_INDEX], arm_pose_pd15[ARM_RARM_INDEX]))
    {
        Arm_AutoEnterIK(ARM_LARM_INDEX);
        Arm_AutoEnterIK(ARM_RARM_INDEX);
        pd13_ik_armed = 0U;
        final_auto_ik_active = 1U;
    }

    /* PD4 双击：该臂执行 arm_pose_pd14，到位后重新进入 IK */
    for (uint8_t pose_arm = 0U; pose_arm < 2U; ++pose_arm)
    {
        if ((pd4_pose_pending & (uint8_t)(1U << pose_arm)) == 0U)
            continue;
        if (Final_SingleArmPoseReached5(pose_arm, arm_pose_pd14[pose_arm]))
        {
            pd4_pose_pending &= (uint8_t)~(1U << pose_arm);
            Arm_AutoEnterIK(pose_arm);
        }
    }

    /* PD3/PD6/PD7/PD5/PD4：选中机械臂末端坐标实时逆解点动（PD13 进入 IK 之后才生效） */
    if (final_auto_ik_active != 0U)
    {
        const uint8_t jog_arm = (final_auto_selected_arm != ARM_LARM_INDEX) ? ARM_RARM_INDEX : ARM_LARM_INDEX;

        /* a4 垂直于地面：只要在自动 IK 里就每周期强制保持，不允许被其它流程关掉 */
        Arm_AutoSetIKVertical(ARM_LARM_INDEX, true);
        Arm_AutoSetIKVertical(ARM_RARM_INDEX, true);
        const bool pd4_edge = (pressed_keys[2] & (uint8_t)(1U << 1U)) != 0U;

        if (pd4_edge && (pd4_pose_pending & (uint8_t)(1U << jog_arm)) == 0U)
        {
            const uint32_t now_ms = HAL_GetTick();
            /* 只要按下 PD4：先开该臂真空泵、关该臂真空电磁阀，松开后保持 */
            Final_SetArmVacuumPump(jog_arm);
            if (pd4_last_press_tick[jog_arm] != 0U &&
                (uint32_t)(now_ms - pd4_last_press_tick[jog_arm]) <= FINAL_PD4_DOUBLE_PRESS_MS)
            {
                pd4_last_press_tick[jog_arm] = 0U;
                Arm_AutoExitIK(jog_arm);
                Arm_ApplySinglePose(jog_arm, arm_pose_pd14[jog_arm]);
                pd4_pose_pending |= (uint8_t)(1U << jog_arm);
            }
            else
            {
                pd4_last_press_tick[jog_arm] = now_ms;
            }
        }

        if ((pd4_pose_pending & (uint8_t)(1U << jog_arm)) != 0U)
            Arm_AutoSetIKJog(jog_arm, 0U, 0U);
        else
            Final_ProcessAutoJog(jog_arm, current_keys[2]);
    }

    final_auto_control_lock = active_key != AUTO_KEY_NONE ? 1U : 0U;
    previous_laser = laser;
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
