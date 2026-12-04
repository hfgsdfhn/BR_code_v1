#ifndef FINAL_TASK_H
#define FINAL_TASK_H

#include "cmsis_os2.h"
#include "status_task.h"

extern osThreadId_t Final_TaskHandle;
extern osThreadId_t Status_TaskHandle;
extern osThreadId_t SuctionCup_TaskHandle;
extern osThreadId_t Arm_TaskHandle;
extern osThreadId_t Chassis_TaskHandle;
extern send_to_final_t g_final_state;

void Final_Task_Init(void);
void Final_Task(void *argument);

#endif
