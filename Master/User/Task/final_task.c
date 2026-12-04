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

void Final_Task_Init(void)
{
    Status_TaskHandle = osThreadNew(Status_Task, NULL, &status_task_attributes);
    SuctionCup_TaskHandle = osThreadNew(SuctionCup_Task, NULL, &suction_cup_task_attributes);
    Arm_TaskHandle = osThreadNew(Arm_Task, NULL, &arm_task_attributes);
    Chassis_TaskHandle = osThreadNew(Chassis_Task_, NULL, &chassis_task_attributes);
    Final_TaskHandle = osThreadNew(Final_Task, NULL, &final_task_attributes);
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
        osDelay(1U);
    }
}
