#ifndef FINAL_TASK_H
#define FINAL_TASK_H

#include "cmsis_os2.h"
#include "status_task.h"
#include "../Mechanism/Upper/arm_config.h"
#include "../Mechanism/Upper/cup_config.h"

extern osThreadId_t Final_TaskHandle;
extern osThreadId_t Status_TaskHandle;
extern osThreadId_t SuctionCup_TaskHandle;
extern osThreadId_t Arm_TaskHandle;
extern osThreadId_t Chassis_TaskHandle;
extern send_to_final_t g_final_state;
extern volatile uint8_t final_auto_mode;
extern volatile uint8_t final_depth_block_detected;
extern volatile uint8_t final_chassis_approach_active;

void auto_arm(Arm_act_t action);
void auto_cup(cup_act_t action);

void Final_Task_Init(void);
void Final_Task(void *argument);

#endif
