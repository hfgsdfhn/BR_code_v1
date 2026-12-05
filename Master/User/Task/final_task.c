#include "final_task.h"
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
volatile uint8_t final_auto_mode = 0U;
volatile uint8_t final_depth_block_detected = 1U;
volatile uint8_t final_chassis_approach_active = 0U;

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

static void Final_AutoStep(void)
{
    static uint8_t auto_started = 0U;
    static uint8_t auto_stage = 0U;

    final_chassis_approach_active = 0U;

    if (final_auto_mode == 0U)
    {
        auto_started = 0U;
        auto_stage = 0U;
        path_name = PATH_STATE_NO;
        gpio_pb7 = 0U;
        gpio_pd4 = 0U;
        return;
    }

    if (auto_started == 0U)
    {
        path_name = GO_TO_SLOPE;
        auto_started = 1U;
        auto_stage = 0U;
    }

    if (auto_stage == 0U &&
        g_final_state.path_flag == RUN_ROLL &&
        g_final_state.is_path_finish == GO_TO_SLOPE)
    {
        if (final_depth_block_detected != 0U)
        {
            Cup_SetTarget(125.0f, 125.0f, 100.0f);
            gpio_pb7 = 1U;
            gpio_pd4 = 1U;
            path_name = DUI_KUAI_DADI;
            auto_stage = 1U;
        }
    }

    if (auto_stage == 1U && g_final_state.path_flag == DIKUAI_OK)
    {
        auto_stage = 2U;
    }

    if (auto_stage == 2U)
    {
        if (g_final_state.stp23l_up_distance_cm > 10.0f ||
            g_final_state.stp23l_down_distance_cm > 10.0f)
        {
            final_chassis_approach_active = 1U;
        }
        else
        {
            final_chassis_approach_active = 0U;
            path_name = PATH_STATE_NO;
            auto_stage = 3U;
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
