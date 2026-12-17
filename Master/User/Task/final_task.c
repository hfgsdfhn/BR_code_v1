#include "final_task.h"
#include "../Communication/guangdian.h"
#include <math.h>
#include <string.h>
#include "arm_task.h"
#include "chassis_task.h"
#include "cup_task.h"
#include "status_task.h"

#define FINAL_ROOT_ROTATE_JOINT    ARM_JOINT_ROTATION
#define FINAL_PA11_ROOT_FIRST_DEG  180.0f
#define FINAL_PA11_ROOT_SECOND_DEG 0.0f
#define FINAL_PA12_ROOT_FIRST_DEG  90.0f
#define FINAL_PA12_ROOT_SECOND_DEG (-90.0f)


#define FINAL_PD13_VALVE_PULSE_MS  100U

#define FINAL_PD14_VALVE_PULSE_MS  100U
#define FINAL_PD14_PLACE_DELAY_MS  400U

#define FINAL_PD14_SHOULDER_LEAD_MS 400U

#define FINAL_ARM_POSE_TIMEOUT_MS 1500U

send_to_final_t g_final_state;
volatile uint8_t final_depth_block_detected = 1U;
volatile uint8_t final_chassis_approach_active = 0U;
volatile uint8_t final_auto_control_lock = 0U;

volatile float Jarm_pose_pd13[2][ARM_JOINT_COUNT] = {{0.0f, 133.39f, 25.59f, 47.76f, 0.0f},
                                                      {0.0f, 127.81f, 45.57f, 25.49f, 0.0f}};
volatile float Jarm_pose_pd13_1[2][ARM_JOINT_COUNT] = {{0.0f, 138.62f, 29.24f, 48.42f, 0.0f},
                                                      {0.0f, 133.09f, 47.44f, 28.49f, 0.0f}};
volatile float Jarm_pose_pd15[2][ARM_JOINT_COUNT] = {{18.0f, 70.0f, 68.0f, 43.0f, 0.0f},
                                                    {18.0f, 70.0f, 68.0f, 43.0f, 0.0f}};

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
static uint8_t pd15_valve_pulse_active;
static uint32_t pd15_valve_pulse_tick;
static uint8_t pd15_pose3_staged;
static uint32_t pd15_pose3_stage_tick;

volatile uint8_t active_key = AUTO_KEY_NONE;

volatile uint8_t final_auto_selected_arm = ARM_LARM_INDEX;
static uint8_t pa11_root_stage;
static uint8_t pa12_root_stage;
static uint8_t pd13_ik_armed;
static uint8_t pd13_new_stage;
static uint32_t pd13_elbow_lead_tick;
static uint8_t pd13_new_pd4_stage[2];
static uint8_t final_auto_ik_active;
static uint8_t pd13_valve_pulse_active;
static uint32_t pd13_valve_pulse_tick;
static uint8_t pd13_place_wait_active;
static uint32_t pd13_place_wait_tick;
static uint8_t pd14_place_delay_active;
static uint32_t pd14_place_delay_tick;
static uint8_t pd14_valve_pulse_active;
static uint32_t pd14_valve_pulse_tick;
static uint8_t pd14_shoulder_lead_active;
static uint8_t pd4_pose_stage[2];

static uint32_t pd4_pose_start_tick[2];
static uint32_t pd14_shoulder_lead_tick;


static void Final_ResetPD14BlockState(void)
{
    if (pd14_valve_pulse_active != 0U)
        gpio_pd11 = 0U;
    pd14_place_delay_active = 0U;
    pd14_place_delay_tick = 0U;
    pd14_valve_pulse_active = 0U;
    pd14_valve_pulse_tick = 0U;
    pd14_shoulder_lead_active = 0U;
    pd14_shoulder_lead_tick = 0U;
}
static uint8_t pd4_pose_pending;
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
    static cup_reach_timer_t timer;
    static float last_target[4];
    static bool target_valid;

    if (!target_valid || last_target[0] != upper || last_target[1] != lower ||
        last_target[2] != uy || last_target[3] != dy)
    {
        last_target[0] = upper; last_target[1] = lower;
        last_target[2] = uy; last_target[3] = dy;
        target_valid = true;
        timer.started = 0U;
    }

    bool reached =
        //    fabsf(suction_feedback_angle[ucup][0U] - upper) <= CUP_REACH_TOLERANCE_DEG &&
           fabsf(suction_feedback_angle[dcup][0U] - lower) <= CUP_REACH_TOLERANCE_DEG &&
           fabsf(suction_feedback_angle[ucup][1U] - uy) <= CUP_REACH_TOLERANCE_DEG &&
           fabsf(suction_feedback_angle[dcup][1U] - dy) <= CUP_REACH_TOLERANCE_DEG;

    return Cup_ReachTimed(&timer, reached);
}

static bool Final_CupM3508Reached(float target)
{
    static cup_reach_timer_t timer;
    static float last_target;
    static bool target_valid;

    if (!target_valid || last_target != target)
    {
        last_target = target;
        target_valid = true;
        timer.started = 0U;
    }

    bool reached = fabsf(suction_feedback_angle[dcup][2U] - target) <= 10.0f;

    return Cup_ReachTimed(&timer, reached);
}

static bool Final_CupJ4310Reached(float target)
{
    static cup_reach_timer_t timer;
    static float last_target;
    static bool target_valid;

    if (!target_valid || last_target != target)
    {
        last_target = target;
        target_valid = true;
        timer.started = 0U;
    }

    bool reached = fabsf(suction_feedback_angle[ucup][2U] - target) <= 5.0f;

    return Cup_ReachTimed(&timer, reached);
}

static bool Final_ArmPoseReached(const volatile float left_pose[ARM_JOINT_COUNT],
                                 const volatile float right_pose[ARM_JOINT_COUNT])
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
        for (uint8_t joint = ARM_JOINT_ROOT; joint <= ARM_JOINT_WRIST; ++joint)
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

    if ((uint32_t)(now - start_tick) >= FINAL_ARM_POSE_TIMEOUT_MS)
    {
        timer_started = false;
        return true;
    }

    return false;
}

static bool Final_SingleArmPoseReached(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT])
{
    static uint8_t last_arm;
    static const volatile float *last_pose;
    static uint32_t start_tick;
    static bool timer_started;
    bool reached = true;
    uint32_t now;

    if (arm >= 2U)
        return false;

    for (uint8_t joint = ARM_JOINT_ROOT; joint <= ARM_JOINT_WRIST; ++joint)
    {
        if (fabsf(arm_feedback_angle[arm][joint] - pose[joint]) > ARM_REACH_TOLERANCE_DEG)
        {
            reached = false;
            break;
        }
    }

    if (reached)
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

    if ((uint32_t)(now - start_tick) >= FINAL_ARM_POSE_TIMEOUT_MS)
    {
        timer_started = false;
        return true;
    }

    return false;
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
    pd13_stage = PD13_FIRST_PRESS;
    pd13_new_stage = 0U;
    pd13_elbow_lead_tick = 0U;
    pd13_new_pd4_stage[0] = 0U;
    pd13_new_pd4_stage[1] = 0U;

    pd14_flow = PD14_FLOW_IDLE;
    final_auto_selected_arm = ARM_LARM_INDEX;
    pa11_root_stage = 0U;
    pa12_root_stage = 0U;
    active_key = AUTO_KEY_NONE;
    pd10_slope_active = false;
    Arm_AutoExitIK(ARM_LARM_INDEX);
    Arm_AutoExitIK(ARM_RARM_INDEX);
    pd13_ik_armed = 0U;
    if (pd13_valve_pulse_active != 0U)
        gpio_pc10 = 0U;
    pd13_valve_pulse_active = 0U;
    pd13_valve_pulse_tick = 0U;
    pd13_place_wait_active = 0U;
    pd13_place_wait_tick = 0U;
    Final_ResetPD14BlockState();
    final_auto_ik_active = 0U;
    pd4_pose_pending = 0U;
    pd4_pose_stage[0] = 0U;
    pd4_pose_stage[1] = 0U;


    pd15_valve_pulse_active = 0U;
    pd15_valve_pulse_tick = 0U;
    pd15_pose3_staged = 0U;
    pd15_pose3_stage_tick = 0U;
    pd4_pose_start_tick[0] = 0U;
    pd4_pose_start_tick[1] = 0U;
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


static void Final_ApplySelectedArmRoot(float degrees)
{
    uint8_t arm = (final_auto_selected_arm != ARM_LARM_INDEX) ? ARM_RARM_INDEX : ARM_LARM_INDEX;
    (void)Arm_ApplyJointTargetDegrees(arm, FINAL_ROOT_ROTATE_JOINT, degrees);
}


static void Final_ProcessAutoJog(uint8_t arm, uint8_t keys)
{
    Arm_AutoSetIKJog(arm,
                       (uint8_t)(((keys & (1U << 3U)) != 0U ? (1U << 0U) : 0U) |
                                  ((keys & (1U << 4U)) != 0U ? (1U << 1U) : 0U)),
                       (uint8_t)(((keys & (1U << 0U)) != 0U ? (1U << 0U) : 0U) |
                                  ((keys & (1U << 2U)) != 0U ? (1U << 1U) : 0U) |
                                  ((keys & (1U << 1U)) != 0U ? (1U << 2U) : 0U)));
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

static void Final_ProcessPD13(void)
{
    switch (pd13_flow)
    {
    case PD13_FLOW_IDLE:
        if (pd13_pressed)
            pd13_flow = PD13_FLOW_PREPARE;
        break;
    case PD13_FLOW_PREPARE:
        Arm_ApplyDualPosePreserveRotation(arm_pose_pd14[ARM_LARM_INDEX], arm_pose_pd14[ARM_RARM_INDEX]);
        if (Final_ArmPoseReached(arm_pose_pd14[ARM_LARM_INDEX], arm_pose_pd14[ARM_RARM_INDEX]))
        {
            path_name = TO_NEAR_L1_PRIVATE_SKY_BLOCK;
            pd13_flow = PD13_FLOW_PATH;
        }
        break;
    case PD13_FLOW_PATH:
        if (g_final_state.is_path_finish == TO_NEAR_L1_PRIVATE_SKY_BLOCK)
        {
            Arm_ApplySinglePosePreserveRotation(ARM_RARM_INDEX, Jarm_pose_pd15[ARM_RARM_INDEX]);
            pd13_flow = PD13_FLOW_PLACE;
        }
        break;
    case PD13_FLOW_PLACE:

        if (pd13_valve_pulse_active != 0U)
        {
            if ((int32_t)(HAL_GetTick() - pd13_valve_pulse_tick) >= (int32_t)FINAL_PD13_VALVE_PULSE_MS)
            {
                gpio_pc10 = 0U;
                pd13_valve_pulse_active = 0U;
                Arm_ApplySinglePosePreserveRotation(ARM_RARM_INDEX, arm_pose_pd14[ARM_RARM_INDEX]);
                pd13_flow = PD13_FLOW_IDLE;
                active_key = AUTO_KEY_NONE;
            }
        }
        else if (pd13_place_wait_active != 0U)
        {
            if ((uint32_t)(HAL_GetTick() - pd13_place_wait_tick) >= 400U)
            {
                gpio_pc11 = 0U;
                gpio_pc10 = 1U;
                pd13_place_wait_active = 0U;
                pd13_valve_pulse_tick = HAL_GetTick();
                pd13_valve_pulse_active = 1U;
            }
        }
        else if (Final_SingleArmPoseReached(ARM_RARM_INDEX, Jarm_pose_pd15[ARM_RARM_INDEX]))
        {
            pd13_place_wait_tick = HAL_GetTick();
            pd13_place_wait_active = 1U;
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
            Final_ResetPD14BlockState();
            pd14_flow = PD14_FLOW_PREPARE;
        }
        break;
    case PD14_FLOW_PREPARE:
        Arm_ApplyDualPosePreserveRotation(arm_pose_pd14[ARM_LARM_INDEX], arm_pose_pd14[ARM_RARM_INDEX]);
        if (Final_ArmPoseReached(arm_pose_pd14[ARM_LARM_INDEX], arm_pose_pd14[ARM_RARM_INDEX]))
        {
            path_name = TO_NEAR_L1_PUBLIC_SKY_BLOCK;
            pd14_flow = PD14_FLOW_PATH;
        }
        break;
    case PD14_FLOW_PATH:
        if (g_final_state.is_path_finish == TO_NEAR_L1_PUBLIC_SKY_BLOCK)
        {
            Arm_ApplySinglePosePreserveRotation(ARM_LARM_INDEX, Jarm_pose_pd15[ARM_LARM_INDEX]);
            pd14_flow = PD14_FLOW_PLACE;
        }
        break;
    case PD14_FLOW_PLACE:
        if (pd14_valve_pulse_active == 0U && pd14_shoulder_lead_active == 0U)
        {
            if (pd14_place_delay_active == 0U &&
                Final_SingleArmPoseReached(ARM_LARM_INDEX, Jarm_pose_pd15[ARM_LARM_INDEX]))
            {
                pd14_place_delay_tick = HAL_GetTick();
                pd14_place_delay_active = 1U;
            }
            if (pd14_place_delay_active != 0U &&
                (int32_t)(HAL_GetTick() - pd14_place_delay_tick) >= (int32_t)FINAL_PD14_PLACE_DELAY_MS)
            {
                pd14_place_delay_active = 0U;
                gpio_pd0 = 0U;
                gpio_pd11 = 1U;
                pd14_valve_pulse_tick = HAL_GetTick();
                pd14_valve_pulse_active = 1U;

                (void)Arm_ApplyJointTargetDegrees(ARM_LARM_INDEX, ARM_JOINT_SHOULDER,
                                                  arm_pose_pd14[ARM_LARM_INDEX][ARM_JOINT_SHOULDER]);
                pd14_shoulder_lead_tick = HAL_GetTick();
                pd14_shoulder_lead_active = 1U;
            }
        }
        if (pd14_valve_pulse_active != 0U &&
            (int32_t)(HAL_GetTick() - pd14_valve_pulse_tick) >= (int32_t)FINAL_PD14_VALVE_PULSE_MS)
        {
            gpio_pd11 = 0U;
            pd14_valve_pulse_active = 0U;
        }
        if (pd14_shoulder_lead_active != 0U &&
            (int32_t)(HAL_GetTick() - pd14_shoulder_lead_tick) >= (int32_t)FINAL_PD14_SHOULDER_LEAD_MS)
        {
            pd14_shoulder_lead_active = 0U;
            Arm_ApplySinglePosePreserveRotation(ARM_LARM_INDEX, arm_pose_pd14[ARM_LARM_INDEX]);
            pd14_flow = PD14_FLOW_PLACE2;
        }
        break;
    case PD14_FLOW_PLACE2:

        if (Final_SingleArmPoseReached(ARM_LARM_INDEX, arm_pose_pd14[ARM_LARM_INDEX]))
        {
            Arm_ApplyDualPose(arm_pose_pd11[ARM_LARM_INDEX], arm_pose_pd11[ARM_RARM_INDEX]);
            path_name = BACK_TO_HANDOFF_THEN_BALL_PICKUP;
            pd14_flow = PD14_FLOW_RETURN_ZERO_AND_PATH;
        }
        break;
    case PD14_FLOW_RETURN_ZERO_AND_PATH:

        if (Final_ArmPoseReached(arm_pose_pd11[ARM_LARM_INDEX], arm_pose_pd11[ARM_RARM_INDEX]))
        {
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
                Cup_SetTarget(205.0f, 545.0f, 95.0f, 100.0f);
                gpio_pd7 = 1U; gpio_pb6 = 1U; gpio_pb7 = 0U; gpio_pd4 = 0U; gpio_pd3 = 0U;
                pd11_flow = PD11_FLOW_PREPARE1;
            }
            break;
        case PD11_FLOW_PREPARE1:
            if (Final_CupM2006Reached(105.0f, 545.0f, 95.0f, 100.0f))
            {
                stp23l_state = 0U;
                pd11_flow = PD11_FLOW_CATCH1;
            }
            break;
        case PD11_FLOW_CATCH1:
            Cup_ServiceLFirstCatchStp23l();
            if(fabsf(common.current_yaw - 1.57) <= 0.05f)path_name = DUI_KUAI_DADI;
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
            if (Final_CupM3508Reached(600.0f))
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
                Cup_SetTarget(330.0f, 830.0f, 5.0f, 10.0f);
                pd11_flow = PD11_FLOW_CATCH3;
            }
            break;
        case PD11_FLOW_CATCH3:
            if (Final_CupM2006Reached(330.0f, 830.0f, 5.0f, 10.0f))
            {
                suction_target[ucup][2U] = 0.0f;
                suction_target[dcup][2U] = 0.0f;
                pd11_flow = PD11_FLOW_CATCH4;
            }
            break;
        case PD11_FLOW_CATCH4:
            if (Final_CupJ4310Reached(0.0f))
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
                Cup_SetTarget(205.0f, 545.0f, 95.0f, 100.0f);
                gpio_pd7 = 1U; gpio_pb6 = 1U; gpio_pb7 = 0U; gpio_pd4 = 0U; gpio_pd3 = 0U;
                pd12_flow = PD12_FLOW_PREPARE1;
            }
            break;
        case PD12_FLOW_PREPARE1:
            if (Final_CupM2006Reached(105.0f, 545.0f, 95.0f, 100.0f))
            {
                stp23l_state = 0U;
                pd12_flow = PD12_FLOW_CATCH1;
            }
            break;
        case PD12_FLOW_CATCH1:
                Cup_ServiceLFirstCatchStp23l();
            if(fabsf(common.current_yaw - 1.57) <= 0.05f)   path_name = DUI_KUAI_DADI;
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
            if (Final_CupM3508Reached(600.0f))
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
                pd12_wait_deadline = HAL_GetTick() + 500U;
                pd12_flow = PD12_FLOW_MOTOR2;
            }
            break;
        case PD12_FLOW_MOTOR2:
            if ((int32_t)(HAL_GetTick() - pd12_wait_deadline) >= 0)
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
                Cup_SetTarget(5.0f, 370.0f, 185.0f, 190.0f);
                suction_target[dcup][2U] = 78.0f;
                path_name = BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF;
                pd12_flow = PD12_FLOW_RETURN;
            }
            break;
        case PD12_FLOW_RETURN:
            if (g_final_state.is_path_finish == BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF)
            {
                Cup_SetTarget(5.0f, 370.0f, 95.0f, 10.0f);
                pd12_wait_deadline = HAL_GetTick() + 1000U;
                suction_target[ucup][2U] = 78.0f;
                pd12_flow = PD12_FLOW_RETURN2;
            }
        case PD12_FLOW_RETURN2:
            if ((int32_t)(HAL_GetTick() - pd12_wait_deadline) >= 0)
            {
                Cup_SetTarget(5.0f, 5.0f, 95.0f, 10.0f);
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
                path_name = TO_FIVE_COLOR_STONE_L2_PREP_POINT;
                Arm_ApplyDualPose(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]);
                pd15_flow = PD15_FLOW_ARM2;
            }
            break;
        case PD15_FLOW_ARM2:
            if (Final_ArmPoseReached(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]))
            {
                Arm_ApplyDualPose(xarm_pose_pd13_1[ARM_LARM_INDEX], xarm_pose_pd13_1[ARM_RARM_INDEX]);
                pd15_flow = PD15_FLOW_PATH;
            }
            break;
        case PD15_FLOW_PATH:
            if (Final_ArmPoseReached(xarm_pose_pd13_1[ARM_LARM_INDEX], xarm_pose_pd13_1[ARM_RARM_INDEX]) && g_final_state.is_path_finish == TO_FIVE_COLOR_STONE_L2_PREP_POINT)
            {
                Arm_ApplyDualPose(xarm_pose_pd13_2[ARM_LARM_INDEX], xarm_pose_pd13_2[ARM_RARM_INDEX]);
                path_name = SHANG_L2;
                pd15_flow = PD15_FLOW_ARM_PREPARE;
            }
            break;
        case PD15_FLOW_ARM_PREPARE:
            if (Final_ArmPoseReached(xarm_pose_pd13_2[ARM_LARM_INDEX], xarm_pose_pd13_2[ARM_RARM_INDEX]) && g_final_state.is_path_finish == SHANG_L2)
            {
                Arm_ApplyDualPose(xarm_pose_pd13_3[ARM_LARM_INDEX], xarm_pose_pd13_3[ARM_RARM_INDEX]);
                pd15_stage = PD15_SECOND_PRESS;
                pd15_flow = PD15_FLOW_PREPARE;
            }
            break;
        default:
            break;
        }
        break;

    case PD15_SECOND_PRESS:
        switch (pd15_flow)
        {
        case PD15_FLOW_PREPARE:
            if (pd15_pressed)
            {
                gpio_pc11 = 0U;
                gpio_pc10 = 1U;
                pd15_wait_deadline = HAL_GetTick() + 50U;
                pd15_flow = PD15_FLOW_DONE;
            }
            break;
        case PD15_FLOW_DONE:
            if ((int32_t)(HAL_GetTick() - pd15_wait_deadline) >= 0)
            {
                gpio_pc10 = 0U;
                pd15_stage = PD15_FIRST_PRESS;
                pd15_flow = PD15_FLOW_IDLE;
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


        Final_ResetAllAutoState();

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

            pd13_stage = PD13_SECOND_PRESS;
            pd13_flow = PD13_FLOW_IDLE;
            Arm_AutoExitIK(ARM_LARM_INDEX);
            Arm_AutoExitIK(ARM_RARM_INDEX);
            final_auto_ik_active = 0U;
            pd4_pose_pending = 0U;
            /* The first PD13 press only moves both arms to Jarm_pose_pd13. */
            pd13_new_stage = 5U;
            pd13_new_pd4_stage[0] = 0U;
            pd13_new_pd4_stage[1] = 0U;
            Arm_ApplyDualPose(Jarm_pose_pd13[ARM_LARM_INDEX], Jarm_pose_pd13[ARM_RARM_INDEX]);
            pd13_ik_armed = 0U;
            active_key = AUTO_KEY_NONE;
        }
        else
        {

            Arm_AutoExitIK(ARM_LARM_INDEX);
            Arm_AutoExitIK(ARM_RARM_INDEX);
            pd13_ik_armed = 0U;
            final_auto_ik_active = 0U;
            pd13_new_stage = 0U;
            pd13_elbow_lead_tick = 0U;
            pd13_new_pd4_stage[0] = 0U;
            pd13_new_pd4_stage[1] = 0U;
            pd13_flow = PD13_FLOW_PREPARE;
            active_key = AUTO_KEY_PD13;
        }
    }
    else if (pd14_pressed)
    {
        if (active_key != AUTO_KEY_NONE && active_key != AUTO_KEY_PD14)
            Final_ResetAllAutoState();
        Final_ResetOtherKeys(AUTO_KEY_PD14);
        Final_ResetPD14BlockState();
        pd14_flow = PD14_FLOW_PREPARE;
        active_key = AUTO_KEY_PD14;
    }
    else if (pa8_pressed)
    {
        final_auto_selected_arm = (final_auto_selected_arm == ARM_LARM_INDEX) ? ARM_RARM_INDEX : ARM_LARM_INDEX;
        pd13_new_pd4_stage[final_auto_selected_arm] = 0U;

        pd4_pose_stage[final_auto_selected_arm] = 0U;
        pd4_pose_pending &= (uint8_t)~(1U << final_auto_selected_arm);
    }
    else if (pa11_pressed)
    {

        Final_ApplySelectedArmRoot(pa11_root_stage == 0U ? FINAL_PA11_ROOT_FIRST_DEG : FINAL_PA11_ROOT_SECOND_DEG);
        pa11_root_stage ^= 1U;
    }
    else if (pa12_pressed)
    {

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


    /*
    if (pd13_ik_armed != 0U &&
        Final_ArmPoseReached(arm_pose_pd13[ARM_LARM_INDEX], arm_pose_pd13[ARM_RARM_INDEX]))
    {
        Arm_AutoEnterIK(ARM_LARM_INDEX);
        Arm_AutoEnterIK(ARM_RARM_INDEX);
        pd13_ik_armed = 0U;
        final_auto_ik_active = 1U;
    }
    */

    for (uint8_t pose_arm = 0U; pose_arm < 2U; ++pose_arm)
    {
        if ((pd4_pose_pending & (uint8_t)(1U << pose_arm)) == 0U)
            continue;
        if (pd4_pose_stage[pose_arm] == 3U &&
            (Final_SingleArmPoseReached(pose_arm, arm_pose_pd15[pose_arm]) ||
             (uint32_t)(HAL_GetTick() - pd4_pose_start_tick[pose_arm]) >= FINAL_ARM_POSE_TIMEOUT_MS))
        {
            pd4_pose_pending &= (uint8_t)~(1U << pose_arm);
            pd4_pose_stage[pose_arm] = 0U;
            pd4_pose_start_tick[pose_arm] = 0U;
            Arm_AutoEnterIK(pose_arm);
        }
        else if (pd4_pose_stage[pose_arm] == 1U &&
            (Final_SingleArmPoseReached(pose_arm, arm_pose_pd15_1[pose_arm]) ||
             (uint32_t)(HAL_GetTick() - pd4_pose_start_tick[pose_arm]) >= FINAL_ARM_POSE_TIMEOUT_MS))
        {
            pd4_pose_stage[pose_arm] = 4U;
            pd4_pose_start_tick[pose_arm] = HAL_GetTick();
        }
        else if (pd4_pose_stage[pose_arm] == 4U &&
                 (uint32_t)(HAL_GetTick() - pd4_pose_start_tick[pose_arm]) >= 500U)
        {
            Arm_ApplySinglePosePreserveRotation(pose_arm, arm_pose_pd14[pose_arm]);
            pd4_pose_stage[pose_arm] = 2U;
            pd4_pose_start_tick[pose_arm] = HAL_GetTick();
        }
        else if (pd4_pose_stage[pose_arm] == 2U &&
                 (Final_SingleArmPoseReached(pose_arm, arm_pose_pd14[pose_arm]) ||
                  (uint32_t)(HAL_GetTick() - pd4_pose_start_tick[pose_arm]) >= FINAL_ARM_POSE_TIMEOUT_MS))
        {
            pd4_pose_pending &= (uint8_t)~(1U << pose_arm);
            pd4_pose_stage[pose_arm] = 5U;
            pd4_pose_start_tick[pose_arm] = 0U;
        }
    }

    if (pd13_new_stage >= 5U)
    {
        const uint8_t jog_arm = (final_auto_selected_arm != ARM_LARM_INDEX) ? ARM_RARM_INDEX : ARM_LARM_INDEX;
        const bool pd4_edge = (pressed_keys[2] & (uint8_t)(1U << 1U)) != 0U;

        if (pd4_edge && (pd4_pose_pending & (uint8_t)(1U << jog_arm)) == 0U)
        {
            if (pd4_pose_stage[jog_arm] == 5U)
            {
            }
            else if (pd13_new_pd4_stage[jog_arm] == 0U)
            {
                Final_SetArmVacuumPump(jog_arm);
                Arm_ApplySinglePose(jog_arm, Jarm_pose_pd13_1[jog_arm]);
                pd13_new_pd4_stage[jog_arm] = 1U;
            }
            else
            {
                Arm_ApplySinglePosePreserveRotation(jog_arm, arm_pose_pd14[jog_arm]);
                pd4_pose_pending |= (uint8_t)(1U << jog_arm);
                pd4_pose_stage[jog_arm] = 2U;
                pd4_pose_start_tick[jog_arm] = HAL_GetTick();
                pd13_new_pd4_stage[jog_arm] = 2U;
            }
        }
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
