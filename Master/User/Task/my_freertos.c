#include "my_freertos.h"
#include "cmsis_os2.h"
#include "bsp_can.h"
#include "bsp_uart.h"
#include "ethernet.h"
#include "arm_task.h"
#include "cup_task.h"
#include "chassis_task.h"
#include "status_task.h"
#include "final_task.h"
osThreadId_t Final_TaskHandle; /* 与 Final_TaskHandle 对应的控制或状态参数 */
osThreadId_t Status_TaskHandle; /* 与 Status_TaskHandle 对应的控制或状态参数 */
osThreadId_t SuctionCup_TaskHandle; /* 夹持或吸盘控制状态 */
osThreadId_t Arm_TaskHandle; /* 机械臂对应关节控制参数 */
osThreadId_t Chassis_TaskHandle; /* 与 Chassis_TaskHandle 对应的控制或状态参数 */
osThreadId_t can_rx_task_handle; /* 与 can_rx_task_handle 对应的控制或状态参数 */
osThreadId_t uart_task_handle; /* 与 uart_task_handle 对应的控制或状态参数 */
osThreadId_t udp_task_handle; /* 与 udp_task_handle 对应的控制或状态参数 */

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
    .stack_size = 512U * 4U,
    .priority = (osPriority_t)osPriorityAboveNormal,
};

static const osThreadAttr_t udp_task_attributes = {
    .name = "W5500_Udp_Task",
    .stack_size = 2048U,
    .priority = osPriorityBelowNormal,
};

static const osThreadAttr_t uart_task_attributes = {
    .name = "Uart_Task",
    .stack_size = 2048U,
    .priority = osPriorityNormal,
};

static const osThreadAttr_t can_rx_task_attributes = {
    .name = "Can_Rx_Task",
    .stack_size = 2048U,
    .priority = osPriorityAboveNormal,
};

static void Queue_Init(void)
{
    Chassis_QueueHandle = osMessageQueueNew(1U, sizeof(send_to_chassis_t), NULL);
    Arm_QueueHandle = osMessageQueueNew(1U, sizeof(send_to_arm_t), NULL);
    Climb_QueueHandle = osMessageQueueNew(1U, sizeof(send_to_climb_t), NULL);
    Cup_QueueHandle = osMessageQueueNew(1U, sizeof(send_to_cup_t), NULL);
    Final_QueueHandle = osMessageQueueNew(1U, sizeof(send_to_final_t), NULL);
    ChassisToStatus_QueueHandle = osMessageQueueNew(CHASSIS_STATUS_QUEUE_DEPTH, sizeof(path_status_t), NULL);
    BspCan_RxQueueInit();
}

void My_FreeRTOS_Init(void)
{
    Queue_Init();
    Arm_TxQueueInit();

    Status_TaskHandle = osThreadNew(Status_Task, NULL, &status_task_attributes);
    SuctionCup_TaskHandle = osThreadNew(SuctionCup_Task, NULL, &suction_cup_task_attributes);
    Arm_TaskHandle = osThreadNew(Arm_Task, NULL, &arm_task_attributes);
    Chassis_TaskHandle = osThreadNew(Chassis_Task_, NULL, &chassis_task_attributes);
    Final_TaskHandle = osThreadNew(Final_Task, NULL, &final_task_attributes);

    can_rx_task_handle = osThreadNew(BspCan_RxTask, NULL, &can_rx_task_attributes);

    udp_task_handle = osThreadNew(W5500_UdpTask, NULL, &udp_task_attributes);
    uart_task_handle = osThreadNew(BspUart_Task, NULL, &uart_task_attributes);
}
