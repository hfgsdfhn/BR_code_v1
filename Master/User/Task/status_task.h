#ifndef STATUS_TASK_H
#define STATUS_TASK_H

#include "remote.h"
#include "cmsis_os2.h"
#include "dt35.h"
#include "chassis.h"
#include "chassis_task.h"
#include <stdint.h>

#define GPIO_INPUT_COUNT 5

typedef struct
{
    float dt35_right;
    float dt35_front;
    remote_t remote;
    chassis_speed_t target_speed;
    chassis_speed_t current_speed;
    chassis_walk_t chassis_walk;
    chassis_walk_t leida;
    chassis_to_status_t chassis_status;
    float target_yaw;
    float current_yaw;
    float stp23l_up_distance_cm;
    float stp23l_down_distance_cm;
    uint32_t sequence;
} status_common_t;

struct send_to_chassis_t
{
    float dt35_right;
    float dt35_front;
    remote_t remote;
    chassis_speed_t target_speed;
    chassis_walk_t chassis_walk;
    chassis_walk_t leida;
    chassis_speed_t current_speed;
    float leg_wheel_speed;
    float target_yaw;
    float current_yaw;
    uint8_t leg_up_flag;
    uint8_t leg_back_flag;
    uint8_t chassis_emmergency_stop;
};

typedef struct
{
    float dt35_right;
    float dt35_front;
    remote_t remote;
    uint32_t sequence;
} send_to_climb_t;

typedef struct
{
    float dt35_right;
    float dt35_front;
    remote_t remote;
    path_flag_e path_flag;
    path_name_e is_path_finish;
    float target_yaw;
    float current_yaw;
    uint32_t sequence;
} send_to_arm_t;

typedef struct
{
    float dt35_right;
    float dt35_front;
    remote_t remote;
    path_flag_e path_flag;
    path_name_e is_path_finish;
    float target_yaw;
    float stp23l_up_distance_cm;
    float stp23l_down_distance_cm;
    uint32_t sequence;
} send_to_cup_t;

typedef struct
{
    float dt35_right;
    float dt35_front;
    remote_t remote;
    path_flag_e path_flag;
    path_name_e is_path_finish;
    float target_yaw;
    float current_yaw;
    float stp23l_up_distance_cm;
    float stp23l_down_distance_cm;
    uint32_t sequence;
} send_to_final_t;

/* 队列消息联合体：用于非阻塞地丢弃一条旧消息 */
typedef union
{
    send_to_chassis_t chassis;
    send_to_arm_t arm;
    send_to_cup_t cup;
    send_to_final_t final_state;
} queue_msg_u;

extern osMessageQueueId_t Chassis_QueueHandle;
extern osMessageQueueId_t Arm_QueueHandle;
extern osMessageQueueId_t Climb_QueueHandle;
extern osMessageQueueId_t Cup_QueueHandle;
extern osMessageQueueId_t Final_QueueHandle;
extern volatile uint8_t final_chassis_approach_active;

extern volatile uint8_t gpio_pb6, gpio_pb7, gpio_pd7;
extern volatile uint8_t gpio_pd1, gpio_pd3, gpio_pd4, gpio_pd5;
extern volatile uint8_t gpio_pd0, gpio_pd11;
extern volatile uint8_t gpio_pc10, gpio_pc11;
extern volatile uint8_t gpio_pa8, gpio_pc9, gpio_pc8;
extern uint8_t gpio_pa8_flag;
extern uint8_t gpio_pc8_flag;
extern uint8_t gpio_pc9_flag;
void Status_InitGpio(void);
void Status_ApplyGpio(void);
void Status_SetManualRightOutput(uint8_t right_active);
void Queue_Init(void);
void Send_to_Chassis(void);
void Send_to_Arm(void);
void Send_to_Climb(void);
void Send_to_Cup(void);
void Send_to_Final(void);
void Status_Task(void *argument);

#endif
