#include "final_task.h"
#include "../Communication/guangdian.h"
#include <math.h>
#include <string.h>
#include "arm_task.h"
#include "chassis_task.h"
#include "cup_task.h"
#include "status_task.h"


osThreadId_t Final_TaskHandle;
//osThreadId_t Status_TaskHandle;
//osThreadId_t SuctionCup_TaskHandle;
//osThreadId_t Arm_TaskHandle;
//osThreadId_t Chassis_TaskHandle;

send_to_final_t g_final_state;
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

typedef enum { PD11_FIRST_PRESS = 0U, PD11_SECOND_PRESS } pd11_stage_e;
typedef enum { PD12_FIRST_PRESS = 0U, PD12_SECOND_PRESS } pd12_stage_e;
typedef enum { PD15_FIRST_PRESS = 0U, PD15_SECOND_PRESS } pd15_stage_e;
typedef enum { PD13_FLOW_IDLE = 0U, PD13_FLOW_PREPARE, PD13_FLOW_PATH, PD13_FLOW_PLACE } pd13_flow_e;
typedef enum { PD14_FLOW_IDLE = 0U, PD14_FLOW_PREPARE, PD14_FLOW_PATH, PD14_FLOW_PLACE } pd14_flow_e;

typedef enum
{
    PD11_FLOW_IDLE = 0U,
    PD11_FLOW_PATH1,
    PD11_FLOW_PREPARE1,
    PD11_FLOW_CATCH1,
    PD11_FLOW_MOTOR1,
    PD11_FLOW_WAIT_SECOND,
    PD11_FLOW_WAIT_SECOND_CUP,
    PD11_FLOW_PATH2,
    PD11_FLOW_CATCH2,
    PD11_FLOW_MOTOR2,
    PD11_FLOW_HOLD2,
    PD11_FLOW_RETURN_PREPARE,
    PD11_FLOW_RETURN
} pd11_flow_e;

typedef enum
{
    PD12_FLOW_IDLE = 0U,
    PD12_FLOW_PATH1,
    PD12_FLOW_PREPARE1,
    PD12_FLOW_CATCH1,
    PD12_FLOW_MOTOR1,
    PD12_FLOW_WAIT_SECOND,
    PD12_FLOW_WAIT_SECOND_CUP,
    PD12_FLOW_PATH2,
    PD12_FLOW_CATCH2,
    PD12_FLOW_MOTOR2,
    PD12_FLOW_HOLD2,
    PD12_FLOW_RETURN_PREPARE,
    PD12_FLOW_RETURN
} pd12_flow_e;

typedef enum
{
    PD15_FLOW_IDLE = 0U,
    PD15_FLOW_PATH1,
    PD15_FLOW_ARM1,
    PD15_FLOW_LASER_DELAY,
    PD15_FLOW_PATH2,
    PD15_FLOW_ARM_PREPARE,
    PD15_FLOW_ARM1_PLACE,
    PD15_FLOW_PLACE_DELAY,
    PD15_FLOW_ARM2_PLACE,
    PD15_FLOW_ARM3_PLACE,
    PD15_FLOW_PLACE_PATH,
    PD15_FLOW_DONE
} pd15_flow_e;

enum { AUTO_KEY_NONE = 0U, AUTO_KEY_PD10 = 10U, AUTO_KEY_PD11 = 11U, AUTO_KEY_PD12 = 12U, AUTO_KEY_PD13 = 13U, AUTO_KEY_PD14 = 14U, AUTO_KEY_PD15 = 15U, AUTO_KEY_PA8 = 16U, AUTO_KEY_PA11 = 17U, AUTO_KEY_PA12 = 18U };
typedef enum { ARM_AUTO_IDLE = 0U, ARM_AUTO_DUAL_PREPARE, ARM_AUTO_PATH, ARM_AUTO_SINGLE_PLACE, ARM_AUTO_DIRECT } arm_auto_flow_e;

volatile pd11_stage_e pd11_stage = PD11_FIRST_PRESS;
volatile pd12_stage_e pd12_stage = PD12_FIRST_PRESS;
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
static arm_auto_flow_e arm_auto_flow;
static uint8_t arm_auto_target;

static bool Final_CupM2006Reached(float upper, float lower, float rotation)
{
    return fabsf(suction_feedback_angle[ucup][0U] - upper) <= 5.0f &&
           fabsf(suction_feedback_angle[dcup][0U] - lower) <= 5.0f &&
           fabsf(suction_feedback_angle[ucup][1U] - rotation) <= 5.0f &&
           fabsf(suction_feedback_angle[dcup][1U] - rotation) <= 5.0f;
}

static bool Final_CupM3508Reached(float target)
{
    return fabsf(suction_feedback_angle[dcup][2U] - target) <= 50.0f;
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
    pd13_flow = PD13_FLOW_IDLE;
    pd14_flow = PD14_FLOW_IDLE;
    arm_auto_flow = ARM_AUTO_IDLE;
    arm_auto_target = 0U;
    active_key = AUTO_KEY_NONE;
    pd10_slope_active = false;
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
    if (key != AUTO_KEY_PD13)
        pd13_flow = PD13_FLOW_IDLE;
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

static void Final_ProcessArmAuto(void)
{
    if (arm_auto_flow == ARM_AUTO_IDLE)
        return;
    if (arm_auto_flow == ARM_AUTO_DUAL_PREPARE)
    {
        Arm_ApplyDualPose(arm_pose_pd14[ARM_LARM_INDEX], arm_pose_pd14[ARM_RARM_INDEX]);
        arm_auto_flow = ARM_AUTO_PATH;
        return;
    }
    if (arm_auto_flow == ARM_AUTO_PATH)
    {
        path_name_e target_path = arm_auto_target == 1U ? TO_NEAR_L1_PRIVATE_SKY_BLOCK : TO_NEAR_L1_PUBLIC_SKY_BLOCK;
        if (Final_ArmPoseReached5(arm_pose_pd14[ARM_LARM_INDEX], arm_pose_pd14[ARM_RARM_INDEX]))
            path_name = target_path;
        if (g_final_state.is_path_finish == target_path)
        {
            uint8_t arm = arm_auto_target == 1U ? ARM_LARM_INDEX : ARM_RARM_INDEX;
            Arm_ApplySinglePose(arm, arm_pose_pd15[arm]);
            arm_auto_flow = ARM_AUTO_SINGLE_PLACE;
        }
        return;
    }
    if (arm_auto_flow == ARM_AUTO_SINGLE_PLACE)
    {
        uint8_t arm = arm_auto_target == 1U ? ARM_LARM_INDEX : ARM_RARM_INDEX;
        if (Final_SingleArmPoseReached5(arm, arm_pose_pd15[arm]))
        {
            arm_auto_flow = ARM_AUTO_IDLE;
            active_key = AUTO_KEY_NONE;
        }
        return;
    }
    if ((arm_auto_target == 3U && Final_SingleArmPoseReached5(ARM_LARM_INDEX, arm_pose_pd11[ARM_LARM_INDEX])) ||
        (arm_auto_target == 4U && Final_SingleArmPoseReached5(ARM_RARM_INDEX, arm_pose_pd11[ARM_RARM_INDEX])) ||
        (arm_auto_target == 5U && Final_ArmPoseReached5(arm_pose_pd11[0], arm_pose_pd11[1])))
    {
        arm_auto_flow = ARM_AUTO_IDLE;
        active_key = AUTO_KEY_NONE;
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
            Arm_ApplySinglePose(ARM_RARM_INDEX, arm_pose_pd15[ARM_RARM_INDEX]);
            pd13_flow = PD13_FLOW_PLACE;
        }
        break;
    case PD13_FLOW_PLACE:
        if (Final_SingleArmPoseReached5(ARM_RARM_INDEX, arm_pose_pd15[ARM_RARM_INDEX]))
        {
            gpio_pd6 = 1U;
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
                pd11_flow = PD11_FLOW_PATH1;
            }
            break;
        case PD11_FLOW_PATH1:
            if (path_name == PATH_STATE_NO)
            {
                Cup_ResetAction();
                Cup_SetTarget(125.0f, 125.0f, 100.0f);
                gpio_pd7 = 1U; gpio_pb6 = 1U; gpio_pb7 = 0U; gpio_pd4 = 0U; gpio_pd3 = 0U;
                pd11_flow = PD11_FLOW_PREPARE1;
            }
            break;
        case PD11_FLOW_PREPARE1:
            if (Final_CupM2006Reached(125.0f, 125.0f, 100.0f))
            {
                stp23l_state = 0U;
                pd11_flow = PD11_FLOW_CATCH1;
            }
            break;
        case PD11_FLOW_CATCH1:
            Cup_ServiceLFirstCatchStp23l();
            if (pd11_pressed)
            {
                pd11_stage = PD11_SECOND_PRESS;
                suction_target[dcup][2U] = 250.0f;
                gpio_pd3 = 1U;
                pd11_flow = PD11_FLOW_MOTOR1;
                active_key = AUTO_KEY_PD11;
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
            if (pd11_pressed)
            {
                suction_target[dcup][2U] = 250.0f;
                gpio_pd3 = 1U;
                pd11_flow = PD11_FLOW_MOTOR1;
                active_key = AUTO_KEY_PD11;
            }
            break;
        case PD11_FLOW_MOTOR1:
            if (Final_CupM3508Reached(250.0f))
            {
                Cup_SetTarget(125.0f, 125.0f, 100.0f);
                pd11_flow = PD11_FLOW_WAIT_SECOND_CUP;
            }
            break;
        case PD11_FLOW_WAIT_SECOND_CUP:
            if (Final_CupM2006Reached(125.0f, 125.0f, 100.0f))
            {
                path_name = TO_NEAR_L1_PUBLIC_BIG_BLOCK;
                pd11_flow = PD11_FLOW_PATH2;
            }
            break;
        case PD11_FLOW_PATH2:
            if (g_final_state.is_path_finish == TO_NEAR_L1_PUBLIC_BIG_BLOCK)
            {
                Cup_SetTarget(780.0f, 730.0f, 10.0f);
                pd11_flow = PD11_FLOW_CATCH2;
            }
            break;
        case PD11_FLOW_CATCH2:
            if (Final_CupM2006Reached(780.0f, 730.0f, 10.0f))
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
                pd11_wait_deadline = HAL_GetTick() + 500U;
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
                path_name = BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF;
                pd11_flow = PD11_FLOW_RETURN;
            }
            break;
        case PD11_FLOW_RETURN:
            if (g_final_state.is_path_finish == BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF)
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
                pd12_flow = PD12_FLOW_PATH1;
            }
            break;
        case PD12_FLOW_PATH1:
            if (path_name == PATH_STATE_NO)
            {
                Cup_ResetAction();
                Cup_SetTarget(125.0f, 125.0f, 100.0f);
                gpio_pd7 = 1U; gpio_pb6 = 1U; gpio_pb7 = 0U; gpio_pd4 = 0U; gpio_pd3 = 0U;
                pd12_flow = PD12_FLOW_PREPARE1;
            }
            break;
        case PD12_FLOW_PREPARE1:
            if (Final_CupM2006Reached(125.0f, 125.0f, 100.0f))
            {
                stp23l_state = 0U;
                pd12_flow = PD12_FLOW_CATCH1;
            }
            break;
        case PD12_FLOW_CATCH1:
            Cup_ServiceLFirstCatchStp23l();
            if (pd12_pressed)
            {
                pd12_stage = PD12_SECOND_PRESS;
                if (Final_CupM2006Reached(125.0f, 125.0f, 100.0f))
                {
                    suction_target[dcup][2U] = 250.0f;
                    gpio_pd3 = 1U;
                    pd12_flow = PD12_FLOW_MOTOR1;
                    active_key = AUTO_KEY_PD12;
                }
                else
                {
                    pd12_flow = PD12_FLOW_WAIT_SECOND;
                    active_key = AUTO_KEY_NONE;
                }
            }
            break;
        default:
            break;
        }
        break;

    case PD12_SECOND_PRESS:
        switch (pd12_flow)
        {
        case PD12_FLOW_WAIT_SECOND:
            if (pd12_pressed && Final_CupM2006Reached(125.0f, 125.0f, 100.0f))
            {
                suction_target[dcup][2U] = 250.0f;
                gpio_pd3 = 1U;
                pd12_flow = PD12_FLOW_MOTOR1;
                active_key = AUTO_KEY_PD12;
            }
            break;
        case PD12_FLOW_MOTOR1:
            if (Final_CupM3508Reached(250.0f))
            {
                Cup_SetTarget(125.0f, 125.0f, 100.0f);
                pd12_flow = PD12_FLOW_WAIT_SECOND_CUP;
            }
            break;
        case PD12_FLOW_WAIT_SECOND_CUP:
            if (Final_CupM2006Reached(125.0f, 125.0f, 100.0f))
            {
                path_name = TO_NEAR_L1_PRIVATE_BIG_BLOCK;
                pd12_flow = PD12_FLOW_PATH2;
            }
            break;
        case PD12_FLOW_PATH2:
            if (g_final_state.is_path_finish == TO_NEAR_L1_PRIVATE_BIG_BLOCK)
            {
                Cup_SetTarget(780.0f, 730.0f, 190.0f);
                pd12_flow = PD12_FLOW_CATCH2;
            }
            break;
        case PD12_FLOW_CATCH2:
            if (Final_CupM2006Reached(780.0f, 730.0f, 190.0f))
            {
                suction_target[dcup][2U] = 0.0f;
                gpio_pd3 = 0U;
                pd12_flow = PD12_FLOW_MOTOR2;
            }
            break;
        case PD12_FLOW_MOTOR2:
            if (Final_CupM3508Reached(0.0f))
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 1U; gpio_pd4 = 1U;
                pd12_wait_deadline = HAL_GetTick() + 500U;
                pd12_flow = PD12_FLOW_HOLD2;
            }
            break;
        case PD12_FLOW_HOLD2:
            if ((int32_t)(HAL_GetTick() - pd12_wait_deadline) >= 0)
            {
                gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 0U; gpio_pd4 = 0U;
                Cup_SetTarget(125.0f, 125.0f, 100.0f);
                pd12_flow = PD12_FLOW_RETURN_PREPARE;
            }
            break;
        case PD12_FLOW_RETURN_PREPARE:
            if (Final_CupM2006Reached(125.0f, 125.0f, 100.0f))
            {
                path_name = BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF;
                pd12_flow = PD12_FLOW_RETURN;
            }
            break;
        case PD12_FLOW_RETURN:
            if (g_final_state.is_path_finish == BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF)
            {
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
    bool pd12_down;

    if (previous_pc3_valid && !previous_pc3 && PC3 != 0U)
    {
        suction_target[ucup][0U] = 5.0f;
        suction_target[ucup][1U] = 5.0f;

        /* Re-arm automatic input whenever PC3 enters automatic mode again. */
        Final_ResetAllAutoState();
        memset(previous_keys, 0, sizeof(previous_keys));
        previous_keys_valid = true;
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
    pd12_down = (current_keys[0] & (1U << 2U)) != 0U;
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

    if (pd13_pressed)
    {
        if (active_key != AUTO_KEY_NONE && active_key != AUTO_KEY_PD13)
            Final_ResetAllAutoState();
        Final_ResetOtherKeys(AUTO_KEY_PD13);
        pd13_flow = PD13_FLOW_PREPARE;
        active_key = AUTO_KEY_PD13;
    }
    else if (pd14_pressed)
    {
        if (active_key != AUTO_KEY_NONE && active_key != AUTO_KEY_PD14)
            Final_ResetAllAutoState();
        Final_ResetOtherKeys(AUTO_KEY_PD14);
        pd14_flow = PD14_FLOW_PREPARE;
        active_key = AUTO_KEY_PD14;
    }
    else if (pa8_pressed || pa11_pressed || pa12_pressed)
    {
        Final_ResetAllAutoState();
        if (pa8_pressed) { gpio_pd5 = 0U; arm_auto_target = 3U; }
        else if (pa11_pressed) { gpio_pd6 = 0U; arm_auto_target = 4U; }
        else { gpio_pd5 = 0U; gpio_pd6 = 0U; arm_auto_target = 5U; }
        if (arm_auto_target == 3U) Arm_ApplySinglePose(ARM_LARM_INDEX, arm_pose_pd11[ARM_LARM_INDEX]);
        else if (arm_auto_target == 4U) Arm_ApplySinglePose(ARM_RARM_INDEX, arm_pose_pd11[ARM_RARM_INDEX]);
        else Arm_ApplyDualPose(arm_pose_pd11[ARM_LARM_INDEX], arm_pose_pd11[ARM_RARM_INDEX]);
        arm_auto_flow = ARM_AUTO_DIRECT;
        active_key = pa8_pressed ? AUTO_KEY_PA8 : (pa11_pressed ? AUTO_KEY_PA11 : AUTO_KEY_PA12);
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
    else if (pd12_pressed || (active_key == AUTO_KEY_NONE && pd12_down))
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
    case AUTO_KEY_PA8:
    case AUTO_KEY_PA11:
    case AUTO_KEY_PA12:
        Final_ProcessArmAuto();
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
