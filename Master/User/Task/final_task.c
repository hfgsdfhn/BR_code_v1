#include "final_task.h"
#include "../Communication/guangdian.h"
#include <math.h>
#include <string.h>
#include "arm_task.h"
#include "chassis_task.h"
#include "cup_task.h"
#include "status_task.h"


osThreadId_t Final_TaskHandle;
osThreadId_t Status_TaskHandle;
osThreadId_t SuctionCup_TaskHandle;
osThreadId_t Arm_TaskHandle;
osThreadId_t Chassis_TaskHandle;

send_to_final_t g_final_state;
volatile uint8_t final_auto_mode = 1U;
volatile uint8_t final_depth_block_detected = 1U;
volatile uint8_t final_chassis_approach_active = 0U;
volatile uint8_t final_auto_control_lock = 0U;

static const osThreadAttr_t final_task_attributes = {
    .name = "Final_Task",
    .stack_size = 512U * 4U,
    .priority = (osPriority_t)osPriorityLow,
};

static const osThreadAttr_t status_task_attributes = {
    .name = "Status_Task",
    .stack_size = 1024U * 4U,
    .priority = (osPriority_t)osPriorityAboveNormal,
};

static const osThreadAttr_t suction_cup_task_attributes = {
    .name = "SuctionCup_Task",
    .stack_size = 512U * 4U,
    .priority = (osPriority_t)osPriorityNormal,
};

static const osThreadAttr_t arm_task_attributes = {
    .name = "Arm_Task",
    .stack_size = 512U * 4U,
    .priority = (osPriority_t)osPriorityNormal,
};

static const osThreadAttr_t chassis_task_attributes = {
    .name = "Chassis_Task",
    .stack_size = 256U * 4U,
    .priority = (osPriority_t)osPriorityBelowNormal,
};

void auto_cup(cup_act_t cup_action)
{
    static cup_act_t active_action = CUP_END;
    if (active_action != cup_action)
    {
        Cup_ResetAction();
        active_action = cup_action;
    }
    switch (cup_action)
    {
    case CUP_PREPARE:
        Cup_SetTarget(125.0f, 125.0f, 100.0f);
        gpio_pb7 = 1U;
        gpio_pd4 = 1U;
        gpio_pd7 = 0U;
        gpio_pb6 = 0U;
        break;
    case CUP_LFIRST_CATCH:
        Cup_ServiceLFirstCatchStp23l();
        break;
    case CUP_LFIRST_PLACE:

        break;
    case CUP_LSECOND_CATCH:

        break;
    case CUP_LSECOND_PLACE:

        break;
    case CUP_LTHIRD_CATCH:

        break;
    case CUP_LTHIRD_PLACE:

        break;
    case CUP_END:
        Cup_SetTarget(5.0f, 5.0f, 5.0f);
        gpio_pb7 = 0U;
        gpio_pd4 = 0U;
        gpio_pd7 = 0U;
        gpio_pb6 = 0U;
        break;
    default:
        break;
    }
}

void auto_arm(Arm_act_t arm_action)
{
    switch (arm_action)
    {
    case ARM_PREPARE:

        break;
    case ARM_LFIRST_CATCH:
        break;
    case ARM_LFIRST_PLACE:
        break;
    case ARM_LSECOND_CATCH:
        break;
    case ARM_LSECOND_PLACE:
        break;
    case ARM_LTHIRD_CATCH:
        break;
    case ARM_LTHIRD_PLACE:
        break;
    case ARM_END:
        break;
    default:
        break;
    }
}

void Final_Task_Init(void)
{
    Status_TaskHandle = osThreadNew(Status_Task, NULL, &status_task_attributes);
    SuctionCup_TaskHandle = osThreadNew(SuctionCup_Task, NULL, &suction_cup_task_attributes);
    Arm_TaskHandle = osThreadNew(Arm_Task, NULL, &arm_task_attributes);
    Chassis_TaskHandle = osThreadNew(Chassis_Task_, NULL, &chassis_task_attributes);
    Final_TaskHandle = osThreadNew(Final_Task, NULL, &final_task_attributes);
}

typedef enum { PD10_FIRST_PRESS = 0U, PD10_SECOND_PRESS } pd10_stage_e;
typedef enum { PD11_FIRST_PRESS = 0U, PD11_SECOND_PRESS } pd11_stage_e;
typedef enum { PD13_FIRST_PRESS = 0U, PD13_SECOND_PRESS } pd13_stage_e;

typedef enum
{
    PD10_FLOW_IDLE = 0U,
    PD10_FLOW_PATH1,
    PD10_FLOW_PREPARE1,
    PD10_FLOW_CATCH1,
    PD10_FLOW_MOTOR1,
    PD10_FLOW_WAIT_SECOND,
    PD10_FLOW_PATH2,
    PD10_FLOW_CATCH2,
    PD10_FLOW_MOTOR2,
    PD10_FLOW_HOLD2,
    PD10_FLOW_RETURN_PREPARE,
    PD10_FLOW_RETURN
} pd10_flow_e;

typedef enum
{
    PD11_FLOW_IDLE = 0U,
    PD11_FLOW_PATH1,
    PD11_FLOW_PREPARE1,
    PD11_FLOW_CATCH1,
    PD11_FLOW_MOTOR1,
    PD11_FLOW_WAIT_SECOND,
    PD11_FLOW_PATH2,
    PD11_FLOW_CATCH2,
    PD11_FLOW_MOTOR2,
    PD11_FLOW_HOLD2,
    PD11_FLOW_RETURN_PREPARE,
    PD11_FLOW_RETURN
} pd11_flow_e;

typedef enum
{
    PD13_FLOW_IDLE = 0U,
    PD13_FLOW_PATH1,
    PD13_FLOW_ARM1,
    PD13_FLOW_LASER_WAIT,
    PD13_FLOW_ARM2,
    PD13_FLOW_PATH2,
    PD13_FLOW_ARM_PREPARE,
    PD13_FLOW_ARM1_PLACE,
    PD13_FLOW_PLACE_DELAY,
    PD13_FLOW_ARM2_PLACE,
    PD13_FLOW_ARM3_PLACE,
    PD13_FLOW_ARM4_PLACE,
    PD13_FLOW_PLACE_PATH,
    PD13_FLOW_DONE
} pd13_flow_e;

enum { AUTO_KEY_NONE = 0U, AUTO_KEY_PD10 = 10U, AUTO_KEY_PD11 = 11U, AUTO_KEY_PD12 = 12U, AUTO_KEY_PD14 = 14U };

static pd10_stage_e pd10_stage = PD10_FIRST_PRESS;
static pd11_stage_e pd11_stage = PD11_FIRST_PRESS;
static pd13_stage_e pd13_stage = PD13_FIRST_PRESS;
static pd10_flow_e pd10_flow = PD10_FLOW_IDLE;
static pd11_flow_e pd11_flow = PD11_FLOW_IDLE;
static pd13_flow_e pd13_flow = PD13_FLOW_IDLE;
static uint32_t pd10_wait_deadline;
static uint32_t pd11_wait_deadline;
static uint32_t pd13_wait_deadline;
static uint8_t active_key = AUTO_KEY_NONE;
static bool pd10_pressed;
static bool pd11_pressed;
static bool pd12_pressed;
static bool pd13_pressed;
static bool pd14_pressed;
static bool pd10_slope_active;
static bool laser_rising;
static bool laser_stable_state;

static bool Final_CupM2006Reached(float upper, float lower, float rotation)
{
    return fabsf(suction_feedback_angle[ucup][0U] - upper) <= 5.0f &&
           fabsf(suction_feedback_angle[dcup][0U] - lower) <= 5.0f &&
           fabsf(suction_feedback_angle[ucup][1U] - rotation) <= 5.0f &&
           fabsf(suction_feedback_angle[dcup][1U] - rotation) <= 5.0f;
}

static bool Final_CupM3508Reached(float target)
{
    return fabsf(suction_feedback_angle[dcup][2U] - target) <= 10.0f;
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

static void Final_ResetAllAutoState(void)
{
    path_name = PATH_STATE_NO;
    final_chassis_approach_active = 0U;
    pd10_stage = PD10_FIRST_PRESS;
    pd11_stage = PD11_FIRST_PRESS;
    pd13_stage = PD13_FIRST_PRESS;
    pd10_flow = PD10_FLOW_IDLE;
    pd11_flow = PD11_FLOW_IDLE;
    pd13_flow = PD13_FLOW_IDLE;
    active_key = AUTO_KEY_NONE;
    pd10_slope_active = false;
}

static bool Final_AutoPending(void)
{
    return active_key != AUTO_KEY_NONE ||
           pd10_slope_active ||
           pd10_stage != PD10_FIRST_PRESS || pd10_flow != PD10_FLOW_IDLE ||
           pd11_stage != PD11_FIRST_PRESS || pd11_flow != PD11_FLOW_IDLE ||
           pd13_stage != PD13_FIRST_PRESS || pd13_flow != PD13_FLOW_IDLE;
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

    if (path_name == PATH_STATE_NO &&
        g_final_state.is_path_finish == GO_TO_SLOPE)
    {
        pd10_slope_active = false;
        active_key = AUTO_KEY_NONE;
    }
}

static void Final_CancelByRemote(void)
{
    Final_ResetAllAutoState();
    gpio_pd5 = 0U;
    gpio_pd3 = 0U;
    gpio_pd7 = 0U;
    gpio_pb6 = 0U;
    gpio_pb7 = 0U;
    gpio_pd4 = 0U;
    final_auto_control_lock = 0U;
}

static void Final_ResetOtherKeys(uint8_t key)
{
    if (key != AUTO_KEY_PD11)
    {
        pd10_stage = PD10_FIRST_PRESS;
        pd10_flow = PD10_FLOW_IDLE;
    }
    if (key != AUTO_KEY_PD12)
    {
        pd11_stage = PD11_FIRST_PRESS;
        pd11_flow = PD11_FLOW_IDLE;
    }
    if (key != AUTO_KEY_PD14)
    {
        pd13_stage = PD13_FIRST_PRESS;
        pd13_flow = PD13_FLOW_IDLE;
    }
}
static void Final_ProcessPD10(void)
{
    switch (pd10_stage)
    {
    case PD10_FIRST_PRESS:
        switch (pd10_flow)
        {
        case PD10_FLOW_IDLE:
            if (pd11_pressed)
            {
                path_name = TO_NEAR_L1_PRIVATE_BIG_BLOCK;
                pd10_flow = PD10_FLOW_PATH1;
            }
            break;
        case PD10_FLOW_PATH1:
            if (path_name == PATH_STATE_NO && g_final_state.is_path_finish == TO_NEAR_L1_PRIVATE_BIG_BLOCK)
            {
                Cup_SetTarget(125.0f, 125.0f, 100.0f);
                gpio_pd7 = 1U; gpio_pb6 = 1U; gpio_pb7 = 0U; gpio_pd4 = 0U; gpio_pd3 = 0U;
                pd10_flow = PD10_FLOW_PREPARE1;
            }
            break;
        case PD10_FLOW_PREPARE1:
            if (Final_CupM2006Reached(125.0f, 125.0f, 100.0f))
            {
                Cup_SetTarget(880.0f, 780.0f, 100.0f);
                pd10_flow = PD10_FLOW_CATCH1;
            }
            break;
        case PD10_FLOW_CATCH1:
            if (Final_CupM2006Reached(880.0f, 780.0f, 100.0f) && pd11_pressed)
            {
                suction_target[dcup][2U] = 300.0f;
                gpio_pd3 = 1U;
                pd10_flow = PD10_FLOW_MOTOR1;
            }
            break;
        case PD10_FLOW_MOTOR1:
            if (Final_CupM3508Reached(300.0f))
            {
                Cup_SetTarget(125.0f, 125.0f, 100.0f);
                pd10_stage = PD10_SECOND_PRESS;
                pd10_flow = PD10_FLOW_WAIT_SECOND;
                active_key = AUTO_KEY_NONE;
            }
            break;
        default:
            break;
        }
        break;

    case PD10_SECOND_PRESS:
        switch (pd10_flow)
        {
        case PD10_FLOW_WAIT_SECOND:
            if (pd11_pressed && Final_CupM2006Reached(125.0f, 125.0f, 100.0f))
            {
                path_name = TO_NEAR_L1_PUBLIC_SKY_BLOCK;
                pd10_flow = PD10_FLOW_PATH2;
                active_key = AUTO_KEY_PD10;
            }
            break;
        case PD10_FLOW_PATH2:
            if (path_name == PATH_STATE_NO && g_final_state.is_path_finish == TO_NEAR_L1_PUBLIC_SKY_BLOCK)
            {
                Cup_SetTarget(780.0f, 730.0f, 10.0f);
                pd10_flow = PD10_FLOW_CATCH2;
            }
            break;
        case PD10_FLOW_CATCH2:
            if (Final_CupM2006Reached(780.0f, 730.0f, 10.0f))
            {
                suction_target[dcup][2U] = 0.0f;
                gpio_pd3 = 0U;
                pd10_flow = PD10_FLOW_MOTOR2;
            }
            break;
        case PD10_FLOW_MOTOR2:
            if (Final_CupM3508Reached(0.0f))
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 1U; gpio_pd4 = 1U;
                pd10_wait_deadline = HAL_GetTick() + 1000U;
                pd10_flow = PD10_FLOW_HOLD2;
            }
            break;
        case PD10_FLOW_HOLD2:
            if ((int32_t)(HAL_GetTick() - pd10_wait_deadline) >= 0)
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 0U; gpio_pd4 = 0U;
                Cup_SetTarget(125.0f, 125.0f, 100.0f);
                pd10_flow = PD10_FLOW_RETURN_PREPARE;
            }
            break;
        case PD10_FLOW_RETURN_PREPARE:
            if (Final_CupM2006Reached(125.0f, 125.0f, 100.0f))
            {
                path_name = BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF;
                pd10_flow = PD10_FLOW_RETURN;
            }
            break;
        case PD10_FLOW_RETURN:
            if (path_name == PATH_STATE_NO && g_final_state.is_path_finish == BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF)
            {
                pd10_stage = PD10_FIRST_PRESS;
                pd10_flow = PD10_FLOW_IDLE;
                active_key = AUTO_KEY_NONE;
            }
            break;
        default:
            break;
        }
        break;
    default:
        pd10_stage = PD10_FIRST_PRESS;
        pd10_flow = PD10_FLOW_IDLE;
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
            if (pd12_pressed)
            {
                path_name = BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF;
                pd11_flow = PD11_FLOW_PATH1;
            }
            break;
        case PD11_FLOW_PATH1:
            if (path_name == PATH_STATE_NO && g_final_state.is_path_finish == BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF)
            {
                Cup_SetTarget(125.0f, 125.0f, 100.0f);
                gpio_pd7 = 1U; gpio_pb6 = 1U; gpio_pb7 = 0U; gpio_pd4 = 0U; gpio_pd3 = 0U;
                pd11_flow = PD11_FLOW_PREPARE1;
            }
            break;
        case PD11_FLOW_PREPARE1:
            if (Final_CupM2006Reached(125.0f, 125.0f, 100.0f))
            {
                Cup_SetTarget(880.0f, 780.0f, 100.0f);
                pd11_flow = PD11_FLOW_CATCH1;
            }
            break;
        case PD11_FLOW_CATCH1:
            if (Final_CupM2006Reached(880.0f, 780.0f, 100.0f) && pd12_pressed)
            {
                suction_target[dcup][2U] = 300.0f;
                gpio_pd3 = 1U;
                pd11_flow = PD11_FLOW_MOTOR1;
            }
            break;
        case PD11_FLOW_MOTOR1:
            if (Final_CupM3508Reached(300.0f))
            {
                Cup_SetTarget(125.0f, 125.0f, 100.0f);
                pd11_stage = PD11_SECOND_PRESS;
                pd11_flow = PD11_FLOW_WAIT_SECOND;
                active_key = AUTO_KEY_NONE;
            }
            break;
        default:
            break;
        }
        break;

    case PD11_SECOND_PRESS:
        switch (pd11_flow)
        {
        case PD11_FLOW_WAIT_SECOND:
            if (pd12_pressed && Final_CupM2006Reached(125.0f, 125.0f, 100.0f))
            {
                path_name = TO_NEAR_L1_PRIVATE_SKY_BLOCK;
                pd11_flow = PD11_FLOW_PATH2;
                active_key = AUTO_KEY_PD11;
            }
            break;
        case PD11_FLOW_PATH2:
            if (path_name == PATH_STATE_NO && g_final_state.is_path_finish == TO_NEAR_L1_PRIVATE_SKY_BLOCK)
            {
                Cup_SetTarget(780.0f, 730.0f, 190.0f);
                pd11_flow = PD11_FLOW_CATCH2;
            }
            break;
        case PD11_FLOW_CATCH2:
            if (Final_CupM2006Reached(780.0f, 730.0f, 190.0f))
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
                pd11_wait_deadline = HAL_GetTick() + 1000U;
                pd11_flow = PD11_FLOW_HOLD2;
            }
            break;
        case PD11_FLOW_HOLD2:
            if ((int32_t)(HAL_GetTick() - pd11_wait_deadline) >= 0)
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 0U; gpio_pd4 = 0U;
                Cup_SetTarget(125.0f, 125.0f, 100.0f);
                pd11_flow = PD11_FLOW_RETURN_PREPARE;
            }
            break;
        case PD11_FLOW_RETURN_PREPARE:
            if (Final_CupM2006Reached(125.0f, 125.0f, 100.0f))
            {
                path_name = BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF;
                pd11_flow = PD11_FLOW_RETURN;
            }
            break;
        case PD11_FLOW_RETURN:
            if (path_name == PATH_STATE_NO && g_final_state.is_path_finish == BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF)
            {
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
        pd11_stage = PD11_FIRST_PRESS;
        pd11_flow = PD11_FLOW_IDLE;
        break;
    }
}

static void Final_ProcessPD13(void)
{
    switch (pd13_stage)
    {
    case PD13_FIRST_PRESS:
        switch (pd13_flow)
        {
        case PD13_FLOW_IDLE:
            if (pd14_pressed)
            {
                path_name = BACK_TO_HANDOFF_THEN_BALL_PICKUP;
                pd13_flow = PD13_FLOW_PATH1;
            }
            break;
        case PD13_FLOW_PATH1:
            if (path_name == PATH_STATE_NO && g_final_state.is_path_finish == BACK_TO_HANDOFF_THEN_BALL_PICKUP)
            {
                Arm_ApplyDualPose(xarm_pose_pd15[ARM_LARM_INDEX], xarm_pose_pd15[ARM_RARM_INDEX]);
                pd13_flow = PD13_FLOW_ARM1;
            }
            break;
        case PD13_FLOW_ARM1:
            if (Final_ArmPoseReached(xarm_pose_pd15[ARM_LARM_INDEX], xarm_pose_pd15[ARM_RARM_INDEX]) && laser_rising)
            {
                pd13_wait_deadline = HAL_GetTick() + 200U;
                laser_rising = false;
                pd13_flow = PD13_FLOW_LASER_WAIT;
            }
            break;
        case PD13_FLOW_LASER_WAIT:
            if ((int32_t)(HAL_GetTick() - pd13_wait_deadline) >= 0)
            {
                Arm_ApplyDualPose(xarm_pose_pd15_1[ARM_LARM_INDEX], xarm_pose_pd15_1[ARM_RARM_INDEX]);
                pd13_flow = PD13_FLOW_ARM2;
            }
            break;
        case PD13_FLOW_ARM2:
            if (Final_ArmPoseReached(xarm_pose_pd15_1[ARM_LARM_INDEX], xarm_pose_pd15_1[ARM_RARM_INDEX]))
            {
                path_name = TO_FIVE_COLOR_STONE_L2_PREP_POINT;
                pd13_flow = PD13_FLOW_PATH2;
            }
            break;
        case PD13_FLOW_PATH2:
            if (path_name == PATH_STATE_NO && g_final_state.is_path_finish == TO_FIVE_COLOR_STONE_L2_PREP_POINT)
            {
                pd13_stage = PD13_SECOND_PRESS;
                pd13_flow = PD13_FLOW_IDLE;
                active_key = AUTO_KEY_NONE;
            }
            break;
        default:
            break;
        }
        break;

    case PD13_SECOND_PRESS:
        switch (pd13_flow)
        {
        case PD13_FLOW_IDLE:
            if (pd14_pressed)
            {
                Arm_ApplyDualPose(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]);
                pd13_flow = PD13_FLOW_ARM_PREPARE;
                active_key = AUTO_KEY_PD14;
            }
            break;
        case PD13_FLOW_ARM_PREPARE:
            if (Final_ArmPoseReached(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]))
            {
                Arm_ApplyDualPose(xarm_pose_pd13_1[ARM_LARM_INDEX], xarm_pose_pd13_1[ARM_RARM_INDEX]);
                gpio_pd5 = 1U;
                pd13_flow = PD13_FLOW_ARM1_PLACE;
            }
            break;
        case PD13_FLOW_ARM1_PLACE:
            if (Final_ArmPoseReached(xarm_pose_pd13_1[ARM_LARM_INDEX], xarm_pose_pd13_1[ARM_RARM_INDEX]))
            {
                pd13_wait_deadline = HAL_GetTick() + 200U;
                pd13_flow = PD13_FLOW_PLACE_DELAY;
            }
            break;
        case PD13_FLOW_PLACE_DELAY:
            if ((int32_t)(HAL_GetTick() - pd13_wait_deadline) >= 0)
            {
                gpio_pd5 = 0U;
                Arm_ApplyDualPose(xarm_pose_pd13_2[ARM_LARM_INDEX], xarm_pose_pd13_2[ARM_RARM_INDEX]);
                pd13_flow = PD13_FLOW_ARM2_PLACE;
            }
            break;
        case PD13_FLOW_ARM2_PLACE:
            if (Final_ArmPoseReached(xarm_pose_pd13_2[ARM_LARM_INDEX], xarm_pose_pd13_2[ARM_RARM_INDEX]))
            {
                Arm_ApplyDualPose(xarm_pose_pd13_3[ARM_LARM_INDEX], xarm_pose_pd13_3[ARM_RARM_INDEX]);
                pd13_flow = PD13_FLOW_ARM3_PLACE;
            }
            break;
        case PD13_FLOW_ARM3_PLACE:
            if (Final_ArmPoseReached(xarm_pose_pd13_3[ARM_LARM_INDEX], xarm_pose_pd13_3[ARM_RARM_INDEX]))
            {
                Arm_ApplyDualPose(xarm_pose_pd13_4[ARM_LARM_INDEX], xarm_pose_pd13_4[ARM_RARM_INDEX]);
                pd13_flow = PD13_FLOW_ARM4_PLACE;
            }
            break;
        case PD13_FLOW_ARM4_PLACE:
            if (Final_ArmPoseReached(xarm_pose_pd13_4[ARM_LARM_INDEX], xarm_pose_pd13_4[ARM_RARM_INDEX]))
            {
                path_name = TO_FIVE_COLOR_STONE_PLACE;
                pd13_flow = PD13_FLOW_PLACE_PATH;
            }
            break;
        case PD13_FLOW_PLACE_PATH:
            if (path_name == PATH_STATE_NO && g_final_state.is_path_finish == TO_FIVE_COLOR_STONE_PLACE)
            {
                gpio_pd5 = 1U;
                pd13_flow = PD13_FLOW_DONE;
                active_key = AUTO_KEY_NONE;
            }
            break;
        case PD13_FLOW_DONE:
            break;
        default:
            break;
        }
        break;
    default:
        pd13_stage = PD13_FIRST_PRESS;
        pd13_flow = PD13_FLOW_IDLE;
        break;
    }
}

static void Final_AutoStep(void)
{
    static uint8_t previous_keys[3];
    static bool previous_keys_valid;
    static bool previous_laser;

    static bool laser_candidate;
    static uint8_t laser_count;
    uint8_t current_keys[3];
    uint8_t pressed_keys[3];
    bool laser;

    final_auto_mode = (PC3 == 0U && g_final_state.remote.online != 0U) ? 1U : 0U;
    if (final_auto_mode == 0U)
    {
        if (active_key != AUTO_KEY_NONE || path_name != PATH_STATE_NO ||
            pd10_stage != PD10_FIRST_PRESS || pd10_flow != PD10_FLOW_IDLE ||
            pd11_stage != PD11_FIRST_PRESS || pd11_flow != PD11_FLOW_IDLE ||
            pd13_stage != PD13_FIRST_PRESS || pd13_flow != PD13_FLOW_IDLE)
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
        pd14_pressed = false;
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

    if (Final_AutoPending() &&
        (fabsf((float)g_final_state.remote.joy_x) >= 20.0f ||
         fabsf((float)g_final_state.remote.joy_y) >= 20.0f))
    {
        Final_CancelByRemote();
        previous_laser = laser;
        return;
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
    else if (pd14_pressed)
    {
        if (active_key != AUTO_KEY_NONE && active_key != AUTO_KEY_PD14)
            Final_ResetAllAutoState();
        Final_ResetOtherKeys(AUTO_KEY_PD14);
        active_key = AUTO_KEY_PD14;
    }

    final_auto_control_lock = active_key != AUTO_KEY_NONE ? 1U : 0U;

    switch (active_key)
    {
    case AUTO_KEY_PD10:
        Final_ProcessPD10Slope();
        break;
    case AUTO_KEY_PD11:
        Final_ProcessPD10();
        break;
    case AUTO_KEY_PD12:
        Final_ProcessPD11();
        break;
    case AUTO_KEY_PD14:
        Final_ProcessPD13();
        break;
    default:
        break;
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
