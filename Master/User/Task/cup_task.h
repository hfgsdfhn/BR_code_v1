
#ifndef SUCTION_CUP_H
#define SUCTION_CUP_H
#include "../Driver/Motor/DJ_M2006/m2006.h"
#include "../Driver/Motor/DJ_M3508/m3508.h"
#include "../Driver/Motor/DM_J4310/j4310.h"
#include "../Driver/Motor/RS_05/rs05.h"
extern j4310_t j4310_ucup;
#include "../Peripheral/CAN/bsp_can.h"
#include "STP-23L.h"
#include <stdbool.h>
#include <stdint.h>

/* 上层按键动作，供自动流程选择具体杯口动作 */
typedef enum
{
    CUP_ACT_NONE,
    CUP_ACT_PD11,
    CUP_ACT_PD13,
    CUP_ACT_PD14,
    CUP_ACT_PD15,
    CUP_ACT_PA8,
    CUP_ACT_PA11,
    CUP_ACT_PA12
} cup_action_t;

extern m2006_t m2006_ucup[1];
extern rs05_t rs05_ucup;
extern m2006_t m2006_dcup[2];
extern m3508_t m3508_dcup[1];

/* 吸盘电机总使能：1=使能（上电默认），0=全部吸盘轴失能（M2006/M3508/J4310/RS05 与 DJ 小板一起停）。 */
extern volatile uint8_t suction_enable;
/* 0: normal MIT control, 1: damping, 2: mechanical zero calibration. */
extern volatile uint8_t j4310_ucup_control_parameter;
/* 0: normal MIT control, 1: damping, 2: mechanical zero calibration. */
extern volatile uint8_t rs05_ucup_control_parameter;
extern volatile float suction_target[2][3];

/* 到位判定的 1.5s 超时兜底：
 * 每下发一次新的控制指令（cup_command_epoch 自增）就开始计时，
 * 1.5s 内仍未收到到位反馈就直接按“到位”处理，避免反馈丢失/电机不动时流程卡死。 */
#define CUP_REACH_TIMEOUT_MS 1500U
#define CUP_REACH_TOLERANCE_DEG 5.0f

typedef struct
{
    uint32_t epoch;
    uint32_t start_tick;
    uint8_t started;
} cup_reach_timer_t;

typedef enum
{
    CUP_WAIT_INITIAL_125,
    CUP_WAIT_780,
    CUP_WAIT_DCUP_200,
    CUP_WAIT_50,
    CUP_WAIT_DCUP_360,
    CUP_WAIT_BEFORE_RELEASE,
    CUP_WAIT_AFTER_RELEASE,
    CUP_WAIT_PA12_FINAL,
    CUP_WAIT_SECOND_PRESS,
    CUP_WAIT_SECOND_PA11_PD7,
    CUP_WAIT_SECOND_PD7,
    CUP_WAIT_SECOND_PB7
} cup_wait_step_t;

extern volatile uint32_t cup_command_epoch;
bool Cup_ReachTimed(cup_reach_timer_t *timer, bool reached);
bool Cup_Reached(float ux, float dx, float uy, float dy);
bool Cup_AxisReached(unsigned side, unsigned axis, float target);
bool Cup_M3508Reached(float minimum, float maximum);
bool Cup_J4310Reached(float target);

extern volatile float suction_feedback_angle[2][3];
extern volatile float stp23l_up_distance_cm;
extern volatile float stp23l_down_distance_cm;

void UStp23lRx(const uint8_t *data, uint16_t size);
void DStp23lRx(const uint8_t *data, uint16_t size);

void Cup_ResetAction(void);
extern volatile uint8_t stp23l_state;
extern bool stp23l_started[2];
extern bool stp23l_done[2];
void Cup_ServiceLFirstCatchStp23l(void);

void SuctionCup_Init(void);
void SuctionCup_OnFrame(const can_frame_t *frame);
void SuctionCup_Service(void);
void Cup_SetTarget(float ux, float dx, float uy, float dy);

void SuctionCup_Task(void *argument);
#define CUP_DCUP_SECOND_PRESS_DELAY_MS 100U
#endif
