#ifndef STATUS_TASK_H
#define STATUS_TASK_H /* 与 STATUS_TASK_H 对应的控制或状态参数 */

#include "remote.h"
#include "cmsis_os2.h"
#include "dt35.h"
#include "chassis.h"
#include "chassis_task.h"
#include <stdint.h>

extern volatile uint8_t pc3_low_mode;
extern volatile uint8_t final_pe0_hold;
extern volatile uint8_t final_pe1_hold;
extern volatile uint8_t final_pe5_trigger;

#define GPIO_INPUT_COUNT 5 /* INPUT 引脚输出状态 */

typedef struct
{
    float dt35_right; /* 测距传感器对应方向距离 */
    float dt35_front; /* 测距传感器对应方向距离 */
    remote_t remote; /* 遥控器输入数据 */
    chassis_speed_t target_speed; /* 底盘目标速度 */
    chassis_speed_t current_speed; /* 底盘当前速度 */
    chassis_walk_t chassis_walk; /* 对应任务消息数据 */
    chassis_walk_t leida; /* 结构体字段运行参数 */
    chassis_to_status_t chassis_status; /* 对应任务消息数据 */
    float target_yaw; /* 底盘目标或当前航向角 */
    float current_yaw; /* 底盘目标或当前航向角 */
    float stp23l_up_distance_cm; /* STP-23L 升降距离参数 */
    float stp23l_down_distance_cm; /* STP-23L 升降距离参数 */
    uint32_t sequence; /* 消息序号，用于检测更新 */
} status_common_t;

struct send_to_chassis_t
{
    float dt35_right; /* 测距传感器对应方向距离 */
    float dt35_front; /* 测距传感器对应方向距离 */
    remote_t remote; /* 遥控器输入数据 */
    chassis_speed_t target_speed; /* 底盘目标速度 */
    chassis_walk_t chassis_walk; /* 对应任务消息数据 */
    chassis_walk_t leida; /* 结构体字段运行参数 */
    chassis_speed_t current_speed; /* 底盘当前速度 */
    float leg_wheel_speed; /* 底盘支腿动作状态 */
    float target_yaw; /* 底盘目标或当前航向角 */
    float current_yaw; /* 底盘目标或当前航向角 */
    uint8_t leg_up_flag; /* 底盘支腿动作状态 */
    uint8_t leg_back_flag; /* 底盘支腿动作状态 */
    uint8_t chassis_emmergency_stop; /* 底盘急停状态 */
};

typedef struct
{
    float dt35_right; /* 测距传感器对应方向距离 */
    float dt35_front; /* 测距传感器对应方向距离 */
    remote_t remote; /* 遥控器输入数据 */
    uint32_t sequence; /* 消息序号，用于检测更新 */
} send_to_climb_t;

typedef struct
{
    float dt35_right; /* 测距传感器对应方向距离 */
    float dt35_front; /* 测距传感器对应方向距离 */
    remote_t remote; /* 遥控器输入数据 */
    path_flag_e path_flag; /* 路径执行标志 */
    path_name_e is_path_finish; /* 路径完成状态 */
    float target_yaw; /* 底盘目标或当前航向角 */
    float current_yaw; /* 底盘目标或当前航向角 */
    uint32_t sequence; /* 消息序号，用于检测更新 */
} send_to_arm_t;

typedef struct
{
    float dt35_right; /* 测距传感器对应方向距离 */
    float dt35_front; /* 测距传感器对应方向距离 */
    remote_t remote; /* 遥控器输入数据 */
    path_flag_e path_flag; /* 路径执行标志 */
    path_name_e is_path_finish; /* 路径完成状态 */
    float target_yaw; /* 底盘目标或当前航向角 */
    float stp23l_up_distance_cm; /* STP-23L 升降距离参数 */
    float stp23l_down_distance_cm; /* STP-23L 升降距离参数 */
    uint32_t sequence; /* 消息序号，用于检测更新 */
} send_to_cup_t;

typedef struct
{
    float dt35_right; /* 测距传感器对应方向距离 */
    float dt35_front; /* 测距传感器对应方向距离 */
    remote_t remote; /* 遥控器输入数据 */
    path_flag_e path_flag; /* 路径执行标志 */
    path_name_e is_path_finish; /* 路径完成状态 */
    float target_yaw; /* 底盘目标或当前航向角 */
    float current_yaw; /* 底盘目标或当前航向角 */
    float stp23l_up_distance_cm; /* STP-23L 升降距离参数 */
    float stp23l_down_distance_cm; /* STP-23L 升降距离参数 */
    uint32_t sequence; /* 消息序号，用于检测更新 */
} send_to_final_t;


typedef union
{
    send_to_chassis_t chassis; /* 对应任务消息数据 */
    send_to_arm_t arm; /* 对应任务消息数据 */
    send_to_cup_t cup; /* 对应任务消息数据 */
    send_to_final_t final_state; /* 对应任务消息数据 */
} queue_msg_u;

extern osMessageQueueId_t Chassis_QueueHandle; /* 底盘任务消息队列句柄 */
extern osMessageQueueId_t Arm_QueueHandle; /* 机械臂任务消息队列句柄 */
extern osMessageQueueId_t Climb_QueueHandle; /* 爬升任务消息队列句柄 */
extern osMessageQueueId_t Cup_QueueHandle; /* 杯体任务消息队列句柄 */
extern osMessageQueueId_t Final_QueueHandle; /* 最终流程任务消息队列句柄 */
extern volatile uint8_t final_chassis_approach_active; /* 功能使能或流程状态标志 */

extern volatile uint8_t gpio_pb6, gpio_pb7, gpio_pd7; /* PD7 引脚输出状态 */
extern volatile uint8_t gpio_pd1, gpio_pd3, gpio_pd4, gpio_pd5; /* PD5 引脚输出状态 */
extern volatile uint8_t gpio_pd0, gpio_pd11; /* PD11 引脚输出状态 */
extern volatile uint8_t gpio_pc10, gpio_pc11; /* PC11 引脚输出状态 */
extern volatile uint8_t gpio_pa8, gpio_pc9, gpio_pc8; /* PC8 引脚输出状态 */
extern uint8_t gpio_pa8_flag; /* PA8 引脚输出状态 */
extern uint8_t gpio_pc8_flag; /* PC8 引脚输出状态 */
extern uint8_t gpio_pc9_flag; /* PC9 引脚输出状态 */

extern status_common_t common; /* 与 common 对应的控制或状态参数 */

void Status_InitGpio(void);
void Status_ApplyGpio(void);
void Queue_Init(void);
void Send_to_Chassis(void);
void Send_to_Arm(void);
void Send_to_Climb(void);
void Send_to_Cup(void);
void Send_to_Final(void);
void Status_Task(void *argument);

#endif
