#ifndef FINAL_TASK_H
#define FINAL_TASK_H /* 与 FINAL_TASK_H 对应的控制或状态参数 */

#include "cmsis_os2.h"
#include "status_task.h"
#include "../Mechanism/Upper/arm_config.h"
#include "../Mechanism/Upper/cup_config.h"

typedef enum { PD11_FIRST_PRESS = 0U /* 第一次 PD11 按键 */, PD11_SECOND_PRESS /* 第二次 PD11 按键 */ } pd11_stage_e;
typedef enum { PD12_FIRST_PRESS = 0U /* 第一次 PD12 按键 */, PD12_SECOND_PRESS /* 第二次 PD12 按键 */ } pd12_stage_e;
typedef enum { PD13_FIRST_PRESS = 0U /* 第一次 PD13 按键 */, PD13_SECOND_PRESS /* 第二次 PD13 按键 */ } pd13_stage_e;
typedef enum { PD15_FIRST_PRESS = 0U /* PD15 按键 */ } pd15_stage_e;
typedef enum { PD10_1_FIRST_PRESS = 0U /* 第一次 PD10 按键 */, PD10_1_SECOND_PRESS /* 第二次 PD10 按键 */ } pd10_1_stage_e;
typedef enum { PA11_FIRST_PRESS = 0U, PA11_SECOND_PRESS } pa11_stage_e;
typedef enum { PD11_1_FIRST_PRESS = 0U /* 第一次 PD11 按键 */, PD11_1_SECOND_PRESS /* 第二次 PD11 按键 */ } pd11_1_stage_e;
typedef enum { PA8_FIRST_PRESS = 0U, PA8_SECOND_PRESS } pa8_stage_e;
typedef enum
{
    FINAL_FIRST_FLOW_IDLE = 0U,
    FINAL_FIRST_FLOW_PATH1,
    FINAL_FIRST_FLOW_PREPARE1,
    FINAL_FIRST_FLOW_WAIT_SECOND,
    FINAL_FIRST_FLOW_WAIT_SECOND2,
    FINAL_FIRST_FLOW_MOTOR1,
    FINAL_FIRST_FLOW_PD14_WAIT
} final_first_flow_e;
typedef final_first_flow_e pd13_first_flow_e;
typedef final_first_flow_e pa12_first_flow_e;
#define PD13_FIRST_FLOW_IDLE FINAL_FIRST_FLOW_IDLE
#define PD13_FIRST_FLOW_PATH1 FINAL_FIRST_FLOW_PATH1
#define PD13_FIRST_FLOW_PREPARE1 FINAL_FIRST_FLOW_PREPARE1
#define PD13_FIRST_FLOW_WAIT_SECOND FINAL_FIRST_FLOW_WAIT_SECOND
#define PD13_FIRST_FLOW_WAIT_SECOND2 FINAL_FIRST_FLOW_WAIT_SECOND2
#define PD13_FIRST_FLOW_MOTOR1 FINAL_FIRST_FLOW_MOTOR1
#define PD13_FIRST_FLOW_PD14_WAIT FINAL_FIRST_FLOW_PD14_WAIT
#define PA12_FIRST_FLOW_IDLE FINAL_FIRST_FLOW_IDLE
#define PA12_FIRST_FLOW_PATH1 FINAL_FIRST_FLOW_PATH1
#define PA12_FIRST_FLOW_PREPARE1 FINAL_FIRST_FLOW_PREPARE1
#define PA12_FIRST_FLOW_WAIT_SECOND FINAL_FIRST_FLOW_WAIT_SECOND
#define PA12_FIRST_FLOW_WAIT_SECOND2 FINAL_FIRST_FLOW_WAIT_SECOND2
#define PA12_FIRST_FLOW_MOTOR1 FINAL_FIRST_FLOW_MOTOR1
#define PA12_FIRST_FLOW_PD14_WAIT FINAL_FIRST_FLOW_PD14_WAIT


typedef enum
{
    PD11_FLOW_IDLE = 0U, /* 流程空闲或无动作状态 */
    PD11_FLOW_PATH1, /* 路径执行阶段 */
    PD11_FLOW_PREPARE1, /* 流程准备阶段 */
    PD11_FLOW_CATCH1, /* 抓取动作阶段 */
    PD11_FLOW_MOTOR1, /* 电机动作阶段 */
    PD11_FLOW_WAIT_SECOND, /* 等待条件满足阶段 */
    PD11_FLOW_WAIT_SECOND2, /* 等待条件满足阶段 */
    PD11_FLOW_WAIT_SECOND3, /* 等待条件满足阶段 */
    PD11_FLOW_WAIT_SECOND_CUP, /* 等待条件满足阶段 */
    PD11_FLOW_PATH2, /* 路径执行阶段 */
    PD11_FLOW_CATCH2, /* 抓取动作阶段 */
    PD11_FLOW_CATCH2_WAIT, /* 等待下方横移轴到位 */
    PD11_FLOW_CATCH3, /* 抓取动作阶段 */
    PD11_FLOW_CATCH4, /* 抓取动作阶段 */
    PD11_FLOW_CATCH5, /* 抓取动作阶段 */
    PD11_FLOW_MOTOR2, /* 电机动作阶段 */
    PD11_FLOW_HOLD2, /* 枚举对应的流程状态 */
    PD11_FLOW_RETURN_PREPARE, /* 流程准备阶段 */
    PD11_FLOW_RETURN /* 返回初始位置阶段 */
} pd11_flow_e;

typedef enum
{
    PD12_FLOW_IDLE = 0U, /* 流程空闲或无动作状态 */
    PD12_FLOW_PATH1, /* 路径执行阶段 */
    PD12_FLOW_PREPARE1, /* 流程准备阶段 */
    PD12_FLOW_CATCH1, /* 抓取动作阶段 */
    PD12_FLOW_MOTOR1, /* 电机动作阶段 */
    PD12_FLOW_WAIT_SECOND, /* 等待条件满足阶段 */
    PD12_FLOW_WAIT_SECOND2, /* 等待条件满足阶段 */
    PD12_FLOW_WAIT_SECOND3, /* 等待条件满足阶段 */
    PD12_FLOW_WAIT_SECOND_CUP, /* 等待条件满足阶段 */
    PD12_FLOW_PATH2, /* 路径执行阶段 */
    PD12_FLOW_CATCH2, /* 抓取动作阶段 */
    PD12_FLOW_CATCH3, /* 抓取动作阶段 */
    PD12_FLOW_CATCH4, /* 抓取动作阶段 */
    PD12_FLOW_MOTOR2, /* 电机动作阶段 */
    PD12_FLOW_HOLD2, /* 枚举对应的流程状态 */
    PD12_FLOW_RETURN_PREPARE, /* 流程准备阶段 */
    PD12_FLOW_RETURN, /* 返回初始位置阶段 */
    PD12_FLOW_RETURN2 /* 返回初始位置阶段 */
} pd12_flow_e;

typedef enum
{ 
    PD13_FLOW_IDLE = 0U, /* 流程空闲或无动作状态 */
    PD13_FLOW_PREPARE, /* 流程准备阶段 */
    PD13_FLOW_PATH, /* 路径执行阶段 */
    PD13_FLOW_PLACE, /* 放置动作阶段 */
    PD13_FLOW_RETURN_ZERO, /* 回到零位姿态阶段 */
    PD13_FLOW_PREPARE2, /* PD13 后续 准备阶段 */
    PD13_FLOW_PATH2, /* PD13 后续 路径阶段 */
    PD13_FLOW_PLACE2, /* PD13 后续 放置阶段 */
    PD13_FLOW_PLACE3, /* PD13 后续 放置后阶段 */
    PD13_FLOW_RETURN_ZERO_AND_PATH2 /* PD13 后续 返回路径阶段 */
} pd13_flow_e;

typedef enum 
{ 
    PD14_FLOW_IDLE = 0U, /* 流程空闲或无动作状态 */
    PD14_FLOW_PD10_PATH, /* 执行 PD10 斜坡路径 */
    PD14_FLOW_CAMERA_WAIT, /* 等待相机 block 数据 */
    PD14_FLOW_PREPARE, /* 流程准备阶段 */
    PD14_FLOW_PATH, /* 路径执行阶段 */
    PD14_FLOW_PLACE, /* 放置动作阶段 */
    PD14_FLOW_PLACE2, /* 放置动作阶段 */
    PD14_FLOW_RETURN_ZERO_AND_PATH /* 路径执行阶段 */
} pd14_flow_e;

typedef enum
{
    PD15_FLOW_IDLE = 0U, /* 流程空闲或无动作状态 */
    PD15_FLOW_ARM1, /* 机械臂动作阶段 */
    PD15_FLOW_ARM2, /* 机械臂动作阶段 */
    PD15_FLOW_LASER_DELAY, /* 激光检测等待阶段 */
    PD15_FLOW_PATH, /* 路径执行阶段 */
    PD15_FLOW_ARM_PREPARE, /* 流程准备阶段 */
    PD15_FLOW_ARM_PREPARE2, /* 流程准备阶段 */
    PD15_FLOW_TEE, /* 流程准备阶段 */
    PD15_FLOW_PREPARE, /* 流程准备阶段 */
    PD15_FLOW_PREPARE2, /* 流程准备阶段 */
    PD15_FLOW_PREPARE3, /* 流程准备阶段 */
    PD15_FLOW_DONE, /* 流程完成状态 */
    PD15_FLOW_L2_DOWN, /* 执行下阶梯 */
    PD15_FLOW_WAIT_L2_DOWN, /* 等待下阶梯完成 */
    PD15_FLOW_WAIT_BEFORE_PE0, /* 等待后执行 PE0 */
    PD15_FLOW_PE0, /* 执行 PE0 */
    PD15_FLOW_PE5,
    PD15_FLOW_BACK
} pd15_flow_e;

typedef enum
{
    PA11_FLOW_IDLE = 0U,
    PA11_FLOW_PATH1,
    PA11_FLOW_PREPARE1,
    PA11_FLOW_CATCH1,
    PA11_FLOW_WAIT_SECOND,
    PA11_FLOW_WAIT_SECOND2,
    PA11_FLOW_WAIT_SECOND3,
    PA11_FLOW_MOTOR1,
    PA11_FLOW_HOLD1,
    PA11_FLOW_PATH2,
    PA11_FLOW_PATH3,
    PA11_FLOW_PATH4,
    PA11_FLOW_PATH5,
    PA11_FLOW_CATCH2_WAIT,
    PA11_FLOW_CATCH2_WAIT2,
    PA11_FLOW_CATCH2_WAIT3,
    PA11_FLOW_CATCH2,
    PA11_FLOW_CATCH3_WAIT,
    PA11_FLOW_CATCH3,
    PA11_FLOW_RETURN
} pa11_flow_e;

typedef enum
{
    PA12_FLOW_IDLE = 0U,
    PA12_FLOW_PREPARE,
    PA12_FLOW_PATH,
    PA12_FLOW_SHANG,
    PA12_FLOW_PLACE_LEFT,
    PA12_FLOW_PLACE_LEFT2,
    PA12_FLOW_VALVE_LEFT,
    PA12_FLOW_RETURN_LEFT,
    PA12_FLOW_PATH_RIGHT,
    PA12_FLOW_PLACE_RIGHT,
    PA12_FLOW_PLACE_RIGHT2,
    PA12_FLOW_VALVE_RIGHT,
    PA12_FLOW_RETURN_RIGHT,
    PA12_FLOW_DONE
} pa12_flow_e;

typedef enum
{
    PA8_FLOW_IDLE = 0U,
    PA8_FLOW_PATH1,
    PA8_FLOW_PREPARE1,
    PA8_FLOW_CATCH1,
    PA8_FLOW_WAIT_SECOND,
    PA8_FLOW_WAIT_SECOND2,
    PA8_FLOW_WAIT_SECOND3,
    PA8_FLOW_MOTOR1,
    PA8_FLOW_HOLD1,
    PA8_FLOW_PATH2,
    PA8_FLOW_PATH3,
    PA8_FLOW_PATH4,
    PA8_FLOW_PATH5,
    PA8_FLOW_CATCH2_WAIT,
    PA8_FLOW_CATCH2_WAIT2,
    PA8_FLOW_CATCH2_WAIT3,
    PA8_FLOW_CATCH2,
    PA8_FLOW_CATCH3_WAIT,
    PA8_FLOW_CATCH3,
    PA8_FLOW_RETURN
} pa8_flow_e;

typedef enum
{
    PD10_1_FLOW_IDLE = 0U,
    PD10_1_FLOW_PATH1,
    PD10_1_FLOW_PREPARE1,
    PD10_1_FLOW_CATCH1,
    PD10_1_FLOW_WAIT_SECOND,
    PD10_1_FLOW_WAIT_SECOND2,
    PD10_1_FLOW_WAIT_SECOND3,
    PD10_1_FLOW_MOTOR1,
    PD10_1_FLOW_HOLD1,
    PD10_1_FLOW_PATH2, /* 路径执行阶段 */
    PD10_1_FLOW_PATH3, /* 路径执行阶段 */
    PD10_1_FLOW_PATH4,
    PD10_1_FLOW_PATH5,
    PD10_1_FLOW_CATCH2_WAIT, /* 等待下方横移轴到位 */
    PD10_1_FLOW_CATCH2_WAIT2,
    PD10_1_FLOW_CATCH2_WAIT3,
    PD10_1_FLOW_CATCH2, /* 抓取动作阶段 */
    PD10_1_FLOW_CATCH3_WAIT,
    PD10_1_FLOW_CATCH3, /* 抓取动作阶段 */
    PD10_1_FLOW_RETURN /* 返回初始位置阶段 */
} pd10_1_flow_e;

typedef enum
{
    PD11_1_FLOW_IDLE = 0U,
    PD11_1_FLOW_PATH1,
    PD11_1_FLOW_PREPARE1,
    PD11_1_FLOW_CATCH1,
    PD11_1_FLOW_WAIT_SECOND,
    PD11_1_FLOW_WAIT_SECOND2,
    PD11_1_FLOW_WAIT_SECOND3,
    PD11_1_FLOW_MOTOR1,
    PD11_1_FLOW_HOLD1,
    PD11_1_FLOW_PATH2, /* 路径执行阶段 */
    PD11_1_FLOW_PATH3, /* 路径执行阶段 */
    PD11_1_FLOW_PATH4,
    PD11_1_FLOW_PATH5,
    PD11_1_FLOW_CATCH2_WAIT, /* 等待下方横移轴到位 */
    PD11_1_FLOW_CATCH2_WAIT2,
    PD11_1_FLOW_CATCH2_WAIT3,
    PD11_1_FLOW_CATCH2, /* 抓取动作阶段 */
    PD11_1_FLOW_CATCH3_WAIT,
    PD11_1_FLOW_CATCH3, /* 抓取动作阶段 */
    PD11_1_FLOW_RETURN /* 返回初始位置阶段 */
} pd11_1_flow_e;

typedef enum
{
    PA8_1_FLOW_IDLE = 0U,
    PA8_1_FLOW_PATH1,
    PA8_1_FLOW_PREPARE1,
    PA8_1_FLOW_CATCH1,
    PA8_1_FLOW_WAIT_SECOND,
    PA8_1_FLOW_WAIT_SECOND2,
    PA8_1_FLOW_MOTOR1,
    PA8_1_FLOW_PD14_WAIT
} pa8_1_flow_e;


enum { AUTO_KEY_NONE = 0U /* 无自动按键 */, AUTO_KEY_PD10 = 10U /* PD10 自动按键 */, AUTO_KEY_PD11 = 11U /* PD11 自动按键 */, AUTO_KEY_PD12 = 12U /* PD12 自动按键 */, AUTO_KEY_PD13 = 13U /* PD13 自动按键 */, AUTO_KEY_PD14 = 14U /* PD14 自动按键 */, AUTO_KEY_PD15 = 15U /* PD15 自动按键 */, AUTO_KEY_PA8 = 18U /* PA8 自动按键 */, AUTO_KEY_PA11 = 19U /* PA11 自动按键 */, AUTO_KEY_PA12 = 20U /* PA12 自动按键 */ };

extern osThreadId_t Final_TaskHandle; /* 与 Final_TaskHandle 对应的控制或状态参数 */
extern osThreadId_t Status_TaskHandle; /* 与 Status_TaskHandle 对应的控制或状态参数 */
extern osThreadId_t SuctionCup_TaskHandle; /* 夹持或吸盘控制状态 */
extern osThreadId_t Arm_TaskHandle; /* 机械臂对应关节控制参数 */
extern osThreadId_t Chassis_TaskHandle; /* 与 Chassis_TaskHandle 对应的控制或状态参数 */
extern send_to_final_t g_final_state; /* 与 g_final_state 对应的控制或状态参数 */
extern volatile uint8_t final_depth_block_detected; /* 与 final_depth_block_detected 对应的控制或状态参数 */
extern volatile uint8_t final_chassis_approach_active; /* 功能使能或流程状态标志 */
extern volatile float g_camera_sky_target_offset_cm[2][3]; /* 左右机械臂相机目标XYZ偏置，单位厘米 */
extern volatile float g_camera_sky_z_descent_speed_cm_s; /* 相机目标下降速度，单位厘米每秒 */
extern volatile float g_camera_sky_z_descent_wait_ms; /* 相机目标下降等待时间，单位毫秒 */
extern volatile float g_camera_sky_ik_timeout_ms; /* 相机目标IK到达超时时间，单位毫秒 */
extern volatile float g_camera_sky_z_descent_cm; /* 相机目标下降距离，单位厘米 */

extern volatile uint8_t final_auto_selected_arm; /* 机械臂对应关节控制参数 */

void auto_arm(Arm_act_t action);
void auto_cup(cup_act_t action);

void Final_Task(void *argument);

#define final_pd13_zero_pose arm_pose_pd14

#define FINAL_ROOT_ROTATE_JOINT    ARM_JOINT_ROTATION /* 机械臂对应关节控制参数 */
#define FINAL_PA11_ROOT_FIRST_DEG  180.0f /* 机械臂对应关节控制参数 */
#define FINAL_PA11_ROOT_SECOND_DEG 0.0f /* 机械臂对应关节控制参数 */
#define FINAL_PA12_ROOT_FIRST_DEG  90.0f /* 机械臂对应关节控制参数 */
#define FINAL_PA12_ROOT_SECOND_DEG 270.0f /* 机械臂对应关节控制参数 */
#define FINAL_PA12_ROOT_THIRD_DEG  90.0f /* 机械臂对应关节控制参数 */

#define FINAL_BLOCK_PULSE_MS  250U /* 放地块到对应区域时的吸盘吹气时间 */
#define FINAL_SKY_VI_MS  50U /* 取天块视觉识别时间 */
#define FINAL_PD13_VALVE_PULSE_MS  40U /* 放天块到塔上时吸盘吹气时间 */
#define FINAL_LASER_STABLE_MS 500U /* 激光连续高电平稳定时间 */


#endif
