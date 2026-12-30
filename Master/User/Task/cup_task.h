
#ifndef SUCTION_CUP_H
#define SUCTION_CUP_H /* 夹持或吸盘控制状态 */
#include "../Driver/Motor/DJI_Motor/DJI_Motor.h"
#include "../Driver/Motor/DM_J4310/j4310.h"
#include "../Driver/Motor/RS_Motor/RS_Motor.h"
extern j4310_t j4310_ucup; /* 杯体机构执行器控制参数 */
#include "../Peripheral/CAN/bsp_can.h"
#include "STP-23L.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    CUP_ACT_NONE, /* 无杯体动作 */
    CUP_ACT_PD11, /* PD11 按键触发动作 */
    CUP_ACT_PD13, /* PD13 按键触发动作 */
    CUP_ACT_PD14, /* PD14 按键触发动作 */
    CUP_ACT_PD15, /* PD15 按键触发动作 */
    CUP_ACT_PA8, /* PA8 按键触发动作 */
    CUP_ACT_PA11, /* PA11 按键触发动作 */
    CUP_ACT_PA12 /* PA12 按键触发动作 */
} cup_action_t;

extern m2006_t m2006_ucup[1]; /* 杯体机构执行器控制参数 */
extern rs_motor_t rs05_ucup; /* 杯体机构执行器控制参数 */
extern m2006_t m2006_dcup[2]; /* 杯体机构执行器控制参数 */
extern m3508_t m3508_dcup[1]; /* 杯体机构执行器控制参数 */

extern volatile uint8_t suction_enable; /* 夹持或吸盘控制状态 */
extern volatile uint8_t j4310_ucup_control_parameter; /* 杯体机构执行器控制参数 */
extern volatile uint8_t rs05_ucup_control_parameter; /* 杯体机构执行器控制参数 */
extern volatile float suction_target[2][3]; /* 按执行器和关节索引存储的目标值 */
extern volatile float pd13_stp_normal_speed_rad_s; /* PD13 步进机构正常速度 */
extern volatile float pd13_stp_decel_speed_rad_s; /* PD13 步进机构减速速度 */
extern volatile float pd13_stp_decel_distance_cm; /* PD13 步进机构减速距离 */
extern volatile float pd13_stp_upper_stop_distance_cm; /* PD13 步进机构上层停止距离 */
extern volatile float pd13_stp_lower_stop_distance_cm; /* PD13 步进机构下层停止距离 */

#define STP23L_ENCODER_STALL_TIMEOUT_MS 500U /* 编码器无变化时停止推进 */
#define CUP_DCUP_SECOND_PRESS_DELAY_MS 100U /* 第二次按键后下层吸盘延时 */
#define CUP_REACH_TIMEOUT_MS 1200U /* 吸盘动作的到位超时，单位为毫秒。 */
#define CUP_REACH_TOLERANCE_DEG 5.0f /* 杯体机构执行器控制参数 */

typedef struct
{
    uint32_t epoch; /* 目标命令版本号，用于识别目标是否改变 */
    uint32_t start_tick; /* 到位计时起始系统节拍 */
    uint8_t started; /* 到位计时器是否已经启动 */
} cup_reach_timer_t;

typedef enum
{
    CUP_WAIT_INITIAL_125, /* 等待初始位置 125 */
    CUP_WAIT_780, /* 等待位置 780 */
    CUP_WAIT_DCUP_200, /* 等待下层杯机构位置 200 */
    CUP_WAIT_50, /* 等待位置 50 */
    CUP_WAIT_DCUP_360, /* 等待下层杯机构位置 360 */
    CUP_WAIT_BEFORE_RELEASE, /* 释放前等待 */
    CUP_WAIT_AFTER_RELEASE, /* 释放后等待 */
    CUP_WAIT_PA12_FINAL, /* PA12 最终动作等待 */
    CUP_WAIT_SECOND_PRESS, /* 等待第二次按键 */
    CUP_WAIT_SECOND_PA11_PD7, /* 等待第二次 PA11 与 PD7 动作 */
    CUP_WAIT_SECOND_PD7, /* 等待第二次 PD7 动作 */
    CUP_WAIT_SECOND_PB7 /* 等待第二次 PB7 动作 */
} cup_wait_step_t;

typedef struct
{
    int32_t last_encoder;
    uint32_t change_tick;
    bool valid;
    bool drive_speed;
} cup_encoder_watch_t;

typedef struct
{
    uint16_t previous_held;
    bool pc3_low_mode;
    bool pc3_valid;
    bool m3508_zero_complete;
    uint8_t rs05_control;
    uint8_t j4310_control;
} cup_history_t;

typedef struct
{
    cup_reach_timer_t timer;
    float target;
} cup_axis_wait_t;

extern volatile uint32_t cup_command_epoch; /* 杯体机构执行器控制参数 */
bool Cup_ReachTimed(cup_reach_timer_t *timer, bool reached);
bool Cup_Reached(float ux, float dx, float uy, float dy);
bool Cup_M3508Reached(float minimum, float maximum);
bool Cup_J4310Reached(float target);

extern volatile float suction_feedback_angle[2][3]; /* 按执行器和关节索引存储的反馈角度 */
extern volatile float stp23l_up_distance_cm; /* 杯体机构执行器控制参数 */
extern volatile float stp23l_down_distance_cm; /* 杯体机构执行器控制参数 */

void UStp23lRx(const uint8_t *data, uint16_t size);
void DStp23lRx(const uint8_t *data, uint16_t size);
bool Cup_ServiceStp23lDistance(void);

void Cup_ResetAction(void);
extern volatile uint8_t stp23l_state; /* 杯体机构执行器控制参数 */
extern volatile uint8_t cup_act_step; /* 杯体机构执行器控制参数 */
extern volatile bool cup_drive_allowed; /* 杯体机构驱动是否允许 */
extern volatile bool pd13_prepare_done; /* 功能使能或流程状态标志 */
extern volatile bool pd13_prepare_pending; /* 功能使能或流程状态标志 */
extern bool stp23l_started[2]; /* 功能使能或流程状态标志 */
extern bool stp23l_done[2]; /* 功能使能或流程状态标志 */

void SuctionCup_Init(void);
void SuctionCup_OnFrame(const can_frame_t *frame);
void SuctionCup_Service(void);
void Cup_SetTarget(float ux, float dx, float uy, float dy);

void SuctionCup_Task(void *argument);
#endif
