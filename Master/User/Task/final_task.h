#ifndef FINAL_TASK_H
#define FINAL_TASK_H

#include "cmsis_os2.h"
#include "status_task.h"
#include "../Mechanism/Upper/arm_config.h"
#include "../Mechanism/Upper/cup_config.h"

/* ---- 自动流程状态机类型定义 ---- */
typedef enum { PD11_FIRST_PRESS = 0U, PD11_SECOND_PRESS } pd11_stage_e;
typedef enum { PD12_FIRST_PRESS = 0U, PD12_SECOND_PRESS } pd12_stage_e;
typedef enum { PD13_FIRST_PRESS = 0U, PD13_SECOND_PRESS } pd13_stage_e;
typedef enum { PD15_FIRST_PRESS = 0U, PD15_SECOND_PRESS } pd15_stage_e;

typedef enum
{ 
    PD13_FLOW_IDLE = 0U, 
    PD13_FLOW_PREPARE, 
    PD13_FLOW_PATH, 
    PD13_FLOW_PLACE 
} pd13_flow_e;
typedef enum 
{ 
    PD14_FLOW_IDLE = 0U, 
    PD14_FLOW_PREPARE, 
    PD14_FLOW_PATH, 
    PD14_FLOW_PLACE,
    PD14_FLOW_PLACE2,
    PD14_FLOW_RETURN_ZERO_AND_PATH
} pd14_flow_e;

typedef enum
{
    PD11_FLOW_IDLE = 0U,
    PD11_FLOW_PATH1,
    PD11_FLOW_PREPARE1,
    PD11_FLOW_CATCH1,
    PD11_FLOW_MOTOR1,
    PD11_FLOW_WAIT_SECOND,
    PD11_FLOW_WAIT_SECOND2,
    PD11_FLOW_WAIT_SECOND_CUP,
    PD11_FLOW_PATH2,
    PD11_FLOW_CATCH2,
    PD11_FLOW_CATCH3,
    PD11_FLOW_CATCH4,
    PD11_FLOW_CATCH5,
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
    PD12_FLOW_WAIT_SECOND2,
    PD12_FLOW_WAIT_SECOND_CUP,
    PD12_FLOW_PATH2,
    PD12_FLOW_CATCH2,
    PD12_FLOW_CATCH3,
    PD12_FLOW_CATCH4,
    PD12_FLOW_MOTOR2,
    PD12_FLOW_HOLD2,
    PD12_FLOW_RETURN_PREPARE,
    PD12_FLOW_RETURN,
    PD12_FLOW_RETURN2
} pd12_flow_e;

typedef enum
{
    PD15_FLOW_IDLE = 0U,
    PD15_FLOW_ARM1,
    PD15_FLOW_ARM2,
    PD15_FLOW_LASER_DELAY,
    PD15_FLOW_PATH,
    PD15_FLOW_ARM_PREPARE,
    PD15_FLOW_ARM_PREPARE2,
    PD15_FLOW_PREPARE,
    PD15_FLOW_DONE
} pd15_flow_e;

enum { AUTO_KEY_NONE = 0U, AUTO_KEY_PD10 = 10U, AUTO_KEY_PD11 = 11U, AUTO_KEY_PD12 = 12U, AUTO_KEY_PD13 = 13U, AUTO_KEY_PD14 = 14U, AUTO_KEY_PD15 = 15U, AUTO_KEY_PA8 = 18U, AUTO_KEY_PA11 = 19U, AUTO_KEY_PA12 = 20U };

extern osThreadId_t Final_TaskHandle;
extern osThreadId_t Status_TaskHandle;
extern osThreadId_t SuctionCup_TaskHandle;
extern osThreadId_t Arm_TaskHandle;
extern osThreadId_t Chassis_TaskHandle;
extern send_to_final_t g_final_state;
extern volatile uint8_t final_depth_block_detected;
extern volatile uint8_t final_chassis_approach_active;
/* 自动模式下 PA8 选中的机械臂：ARM_LARM_INDEX=左臂（默认），ARM_RARM_INDEX=右臂 */
extern volatile uint8_t final_auto_selected_arm;

void auto_arm(Arm_act_t action);
void auto_cup(cup_act_t action);

void Final_Task(void *argument);

#define FINAL_ROOT_ROTATE_JOINT    ARM_JOINT_ROTATION
#define FINAL_PA11_ROOT_FIRST_DEG  180.0f
#define FINAL_PA11_ROOT_SECOND_DEG 0.0f
#define FINAL_PA12_ROOT_FIRST_DEG  90.0f
#define FINAL_PA12_ROOT_SECOND_DEG (-90.0f)

#define FINAL_PD13_VALVE_PULSE_MS  100U

#define FINAL_PD14_VALVE_PULSE_MS  100U
#define FINAL_PD14_PLACE_DELAY_MS  400U
#define FINAL_PD14_SHOULDER_LEAD_MS 400U

#define FINAL_ARM_POSE_TIMEOUT_MS 1000U

#endif
