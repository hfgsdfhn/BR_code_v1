#include "status_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_can.h"
#include "mins_imu.h"
#include "board_can.h"
#include "my_main.h"
#include "br_protocol.h"
#include "cup_task.h"
#include "WS2812B.h"
#include "dataset_capture.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>

osMessageQueueId_t Chassis_QueueHandle; /* 底盘任务消息队列句柄 */
osMessageQueueId_t Arm_QueueHandle; /* 机械臂任务消息队列句柄 */
osMessageQueueId_t Climb_QueueHandle; /* 爬升任务消息队列句柄 */
osMessageQueueId_t Cup_QueueHandle; /* 杯体任务消息队列句柄 */
osMessageQueueId_t Final_QueueHandle; /* 最终流程任务消息队列句柄 */

volatile uint8_t gpio_pb6 = 0U; /* PB6 引脚输出状态 */
volatile uint8_t gpio_pb7 = 0U; /* PB7 引脚输出状态 */
volatile uint8_t gpio_pd7 = 0U; /* PD7 引脚输出状态 */
volatile uint8_t gpio_pd1 = 0U; /* PD1 引脚输出状态 */
volatile uint8_t gpio_pd3 = 0U; /* PD3 引脚输出状态 */
volatile uint8_t gpio_pd4 = 0U; /* PD4 引脚输出状态 */
volatile uint8_t gpio_pd5 = 0U; /* PD5 引脚输出状态 */
volatile uint8_t gpio_pd0 = 0U; /* PD0 引脚输出状态 */
volatile uint8_t gpio_pd11 = 0U; /* PD11 引脚输出状态 */
volatile uint8_t gpio_pc10 = 0U; /* PC10 引脚输出状态 */
volatile uint8_t gpio_pc11 = 0U; /* PC11 引脚输出状态 */

volatile uint8_t gpio_pa8 = 0U; /* PA8 引脚输出状态 */
volatile uint8_t gpio_pc9 = 0U; /* PC9 引脚输出状态 */
volatile uint8_t gpio_pc8 = 0U; /* PC8 引脚输出状态 */

static uint32_t status_sequence; /* 通信或动作状态序号，用于检测消息新旧和流程推进 */
static bool planned_yaw_initialized; /* 底盘规划航向角初始化状态 */

static status_common_t status_snapshot;
static uint8_t snapshot_ready;

/* 只在复制时保护快照，网口组帧和发送不占用临界区。 */
uint8_t Status_GetSnapshot(status_common_t *snapshot)
{
    uint8_t ready;
    taskENTER_CRITICAL();
    ready = snapshot_ready;
    *snapshot = status_snapshot;
    taskEXIT_CRITICAL();
    return ready;
}

status_common_t common = {
    .chassis_status = {
        .path_flag = STOP_ROLL,
        .is_path_finish = PATH_STATE_NO,
        .target_yaw = 0.0f
    }
};


uint8_t gpio_pa8_flag; /* PA8 引脚输出状态 */
uint8_t gpio_pc8_flag; /* PC8 引脚输出状态 */
uint8_t gpio_pc9_flag; /* PC9 引脚输出状态 */

void Status_InitGpio(void)
{
    gpio_pb6 = 0U; gpio_pb7 = 0U; gpio_pd7 = 0U;
    gpio_pd1 = 0U; gpio_pd3 = 0U; gpio_pd4 = 0U; gpio_pd5 = 0U;
    gpio_pd0 = 0U; gpio_pd11 = 0U;
    gpio_pc10 = 0U; gpio_pc11 = 0U;
}

void receive_chassis(send_to_chassis_t *send)
{
    chassis_to_status_t status;
    if (osMessageQueueGet(ChassisToStatus_QueueHandle, &status, NULL, 0U) == osOK)
    {
        common.chassis_status = status;
        if (PC3 != 0U && path_name != PATH_STATE_NO && status.path_flag == RUN_ROLL)
        {
            send->target_yaw = status.target_yaw;
        }
    }
}

void Status_ApplyGpio(void)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, gpio_pb6 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, gpio_pb7 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_7, gpio_pd7 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_1, gpio_pd1 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_3, gpio_pd3 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, gpio_pd4 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_5, gpio_pd5 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0, gpio_pd0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_11, gpio_pd11 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_11, gpio_pc11 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10, gpio_pc10 ? GPIO_PIN_SET : GPIO_PIN_RESET);

    if (HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_8) && gpio_pa8_flag < GPIO_INPUT_COUNT)gpio_pa8_flag++;
    else if(!HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_8) && gpio_pa8_flag >0)gpio_pa8_flag--;
    if(gpio_pa8_flag >= GPIO_INPUT_COUNT)   gpio_pa8 = 1;
    else gpio_pa8 = 0;

    if (HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_8) && gpio_pc8_flag < GPIO_INPUT_COUNT)gpio_pc8_flag++;
    else if(!HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_8) && gpio_pc8_flag >0)gpio_pc8_flag--;
    if(gpio_pc8_flag >= GPIO_INPUT_COUNT)   gpio_pc8 = 1;
    else gpio_pc8 = 0;

    if (HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_9) && gpio_pc9_flag < GPIO_INPUT_COUNT)gpio_pc9_flag++;
    else if(!HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_9) && gpio_pc9_flag >0)gpio_pc9_flag--;
    if(gpio_pc9_flag >= GPIO_INPUT_COUNT)   gpio_pc9 = 1;
    else gpio_pc9 = 0;
}

void Queue_Init(void)
{
    Chassis_QueueHandle = osMessageQueueNew(1U, sizeof(send_to_chassis_t), NULL);
    Arm_QueueHandle = osMessageQueueNew(1U, sizeof(send_to_arm_t), NULL);
    Climb_QueueHandle = osMessageQueueNew(1U, sizeof(send_to_climb_t), NULL);
    Cup_QueueHandle = osMessageQueueNew(1U, sizeof(send_to_cup_t), NULL);
    Final_QueueHandle = osMessageQueueNew(1U, sizeof(send_to_final_t), NULL);
    Chassis_StatusQueueInit();
}

void motor_to_world_speed(DJI_Board *real, status_common_t * common)
{
    float w0 = real->wheel_speed_mps[0]; 
    float w1 = real->wheel_speed_mps[1]; 
    float w2 = -real->wheel_speed_mps[2];
    float w3 = -real->wheel_speed_mps[3];

    common->current_speed.vx = (w0 + w1 + w2 + w3) / (4.0f) * 1.414f;
    common->current_speed.vy = -(w0 - w1 - w2 + w3) / (4.0f) * 1.414f;
    common->current_speed.vw = (w0 + w1 - w2 - w3) / (4.0f * 0.28853451f);

}

static void Status_ReadAll(void)
{
    memset(&common.remote, 0, sizeof(common.remote));

    common.dt35_right = 0.0f;
    common.dt35_front = 0.0f;
    common.current_speed = (chassis_speed_t){0};
    common.pos.x = g_br_pose.x_mm / 1000.0f;
    common.pos.y = -g_br_pose.y_mm /1000.0f;
    common.pos.z = g_br_pose.z_mm /1000.0f;
    common.stp23l_up_distance_cm = 0.0f;
    common.stp23l_down_distance_cm = 0.0f;
    common.sequence = 0U;
    Remote_GetState(&common.remote);
    common.upper_load = key_is_pressed(REMOTE_KEY_PE4);

    pc3_low_mode = (common.remote.switch_state & (1U << 5U)) != 0U;
    common.current_yaw = g_imu.euler.yaw / CHASSIS_RAD_TO_DEG;
    motor_to_world_speed(&DJI_Board_FeedBack, &common);
    DatasetCapture_Poll(common.remote.switch_state, (uint8_t)((common.remote.key[0] >> 4U) & 1U), common.current_speed.vx, common.current_speed.vy, common.current_speed.vw);
    if ((g_imu.update_count != 0U) && !planned_yaw_initialized)
    {
        common.target_yaw = common.current_yaw;
        planned_yaw_initialized = true;
    }
    common.stp23l_up_distance_cm = stp23l_up_distance_cm;
    common.stp23l_down_distance_cm = stp23l_down_distance_cm;
    common.sequence = ++status_sequence;
}

static void Queue_PublishLatest(osMessageQueueId_t queue, const void *message)
{
    queue_msg_u discarded;
    if (queue == NULL || message == NULL)
        return;
    if (osMessageQueuePut(queue, message, 0U, 0U) != osOK &&
        osMessageQueueGet(queue, &discarded, NULL, 0U) == osOK)
        osMessageQueuePut(queue, message, 0U, 0U);
}

void Send_to_Chassis(void)
{
    send_to_chassis_t chassis = {0};
    chassis.remote = common.remote;
    chassis.target_speed = common.target_speed;
    chassis.target_yaw = common.target_yaw;
    chassis.current_yaw = g_imu.euler.yaw / CHASSIS_RAD_TO_DEG;
    chassis.current_speed = common.current_speed;
    chassis.pos = common.pos;
    key_to_chassis(&chassis);
    joy_to_mps(&chassis);
    receive_chassis(&chassis);
    common.target_speed = chassis.target_speed;
    common.target_yaw = chassis.target_yaw;
    Queue_PublishLatest(Chassis_QueueHandle, &chassis);
}

void Send_to_Arm(void)
{
    send_to_arm_t arm;
    arm.dt35_right = common.dt35_right;
    arm.dt35_front = common.dt35_front;
    arm.remote = common.remote;
    arm.path_flag = common.chassis_status.path_flag;
    arm.is_path_finish = common.chassis_status.is_path_finish;
    arm.target_yaw = common.chassis_status.target_yaw;
    arm.sequence = common.sequence;
    Queue_PublishLatest(Arm_QueueHandle, &arm);
}

void Send_to_Climb(void)
{
    send_to_climb_t climb;
    climb.dt35_right = common.dt35_right;
    climb.dt35_front = common.dt35_front;
    climb.remote = common.remote;
    climb.sequence = common.sequence;
    Queue_PublishLatest(Climb_QueueHandle, &climb);
}

void Send_to_Cup(void)
{
    send_to_cup_t cup;
    cup.dt35_right = common.dt35_right;
    cup.dt35_front = common.dt35_front;
    cup.remote = common.remote;
    cup.path_flag = common.chassis_status.path_flag;
    cup.is_path_finish = common.chassis_status.is_path_finish;
    cup.target_yaw = common.chassis_status.target_yaw;
    cup.stp23l_up_distance_cm = common.stp23l_up_distance_cm;
    cup.stp23l_down_distance_cm = common.stp23l_down_distance_cm;
    cup.sequence = common.sequence;
    Queue_PublishLatest(Cup_QueueHandle, &cup);
}

void Send_to_Final(void)
{
    send_to_final_t final_state = {0};
    final_state.dt35_right = common.dt35_right;
    final_state.dt35_front = common.dt35_front;
    final_state.remote = common.remote;
    final_state.path_flag = common.chassis_status.path_flag;
    final_state.is_path_finish = common.chassis_status.is_path_finish;
    final_state.target_yaw = common.chassis_status.target_yaw;
    final_state.current_yaw = common.current_yaw;
    final_state.stp23l_up_distance_cm = common.stp23l_up_distance_cm;
    final_state.stp23l_down_distance_cm = common.stp23l_down_distance_cm;
    final_state.sequence = common.sequence;
    Queue_PublishLatest(Final_QueueHandle, &final_state);
}
void Status_Task(void *argument)
{
    (void)argument;
    uint32_t tick;
    static bool can1_bus_off_prev;
    static bool can2_bus_off_prev;
    static bool can3_bus_off_prev;

    Status_InitGpio();
    WS2812B_Init(&LEDStrip, 20U);
    LEDStrip_setcolor(&LEDStrip, 1U, 20U, LEDStrip_R, LEDStrip_G, LEDStrip_B, LEDStrip_Brightness);

    uint8_t last_led_r = LEDStrip_R;
    uint8_t last_led_g = LEDStrip_G;
    uint8_t last_led_b = LEDStrip_B;
    float last_led_brightness = LEDStrip_Brightness;
    uint8_t pending_led_r = last_led_r;
    uint8_t pending_led_g = last_led_g;
    uint8_t pending_led_b = last_led_b;
    float pending_led_brightness = last_led_brightness;
    uint8_t led_parameter_stable_count = 0U;

    tick = osKernelGetTickCount();

    for (;;)
    {
        uint8_t current_led_r = LEDStrip_R;
        uint8_t current_led_g = LEDStrip_G;
        uint8_t current_led_b = LEDStrip_B;
        float current_led_brightness = LEDStrip_Brightness;

        if ((current_led_r != pending_led_r) ||
            (current_led_g != pending_led_g) ||
            (current_led_b != pending_led_b) ||
            (current_led_brightness != pending_led_brightness))
        {
            pending_led_r = current_led_r;
            pending_led_g = current_led_g;
            pending_led_b = current_led_b;
            pending_led_brightness = current_led_brightness;
            led_parameter_stable_count = 0U;
        }
        else if (led_parameter_stable_count < 10U)
        {
            led_parameter_stable_count++;
        }

        if ((led_parameter_stable_count >= 10U) &&
            ((pending_led_r != last_led_r) ||
             (pending_led_g != last_led_g) ||
             (pending_led_b != last_led_b) ||
             (pending_led_brightness != last_led_brightness)))
        {
            LEDStrip_setcolor(&LEDStrip, 1U, 20U,
                              pending_led_r, pending_led_g, pending_led_b,
                              pending_led_brightness);
            last_led_r = pending_led_r;
            last_led_g = pending_led_g;
            last_led_b = pending_led_b;
            last_led_brightness = pending_led_brightness;
        }

        bool can1_bus_off = ((hfdcan1.Instance->PSR & FDCAN_PSR_BO) != 0U);
        bool can2_bus_off = ((hfdcan2.Instance->PSR & FDCAN_PSR_BO) != 0U);
        bool can3_bus_off = ((hfdcan3.Instance->PSR & FDCAN_PSR_BO) != 0U);

        if (can1_bus_off && !can1_bus_off_prev) can1_diag.bus_off_count++;
        if (can2_bus_off && !can2_bus_off_prev) can2_diag.bus_off_count++;
        if (can3_bus_off && !can3_bus_off_prev) can3_diag.bus_off_count++;
        can1_bus_off_prev = can1_bus_off;
        can2_bus_off_prev = can2_bus_off;
        can3_bus_off_prev = can3_bus_off;

        BspCan_Service();
        Status_ReadAll();
        Send_to_Chassis();
        Send_to_Arm();
        Send_to_Climb();
        Send_to_Cup();
        Send_to_Final();
        Status_ApplyGpio();
        taskENTER_CRITICAL();
        status_snapshot = common;
        snapshot_ready = 1U;
        taskEXIT_CRITICAL();
        tick += 2U;
        osDelayUntil(tick);
    }
}
