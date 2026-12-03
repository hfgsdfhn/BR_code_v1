#include "my_main.h"
#include "can.h"
#include "cmsis_os2.h"
#include "gpio.h"
extern void XpDjBoard_H723_OnHostFrame(const can_frame_t *frame, m2006_t motors[2]);
extern void XpDjBoard_H723_ApplyLocalConfig(m2006_t motors[2]);
extern void XpDjBoard_H723_SendFeedback(const m2006_t *motor);
m2006_t board_m2006[2];
volatile uint8_t board_cup_enable = 1U;

#define BOARD_CAN_HOST_TIMEOUT_MS 100U
#define BOARD_CAN_ERROR_PULSE_MS 1000U

static uint32_t board_last_host_frame_tick;
static uint32_t board_can_error_until_tick;
static bool board_can_error_active;
static bool board_host_frame_seen;

void Board_CanHostFrameParsed(void)
{
    board_last_host_frame_tick = HAL_GetTick();
    board_host_frame_seen = true;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_SET);
}

void Board_CanFeedbackSent(void)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
}

void Board_CanCommunicationError(void)
{
    uint32_t now = HAL_GetTick();
    if (!board_can_error_active)
    {
        board_can_error_active = true;
        board_can_error_until_tick = now + BOARD_CAN_ERROR_PULSE_MS;
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);
    }
}

void Board_CanStatusStep(void)
{
    uint32_t now = HAL_GetTick();
    bool communication_error = BspCan_HasBusOff() ||
        (!board_host_frame_seen || (now - board_last_host_frame_tick) > BOARD_CAN_HOST_TIMEOUT_MS);
    if (communication_error)
        Board_CanCommunicationError();
    else
        board_can_error_active = false;
    if (board_can_error_active && (int32_t)(now - board_can_error_until_tick) >= 0)
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);
}
void BspCan_OnFrame(const can_frame_t *frame)
{
    if (!frame)
        return;
    XpDjBoard_H723_OnHostFrame(frame, board_m2006);
    if (frame->hcan == &hcan2)
    {
        (void)M2006_OnFrame(&board_m2006[0], frame);
        (void)M2006_OnFrame(&board_m2006[1], frame);
    }
}
void My_Main(void)
{
}
void Board_CupTaskInit(void)
{
    if (!BspCan_RxQueueInit())
        Error_Handler();
    if (M2006_Init(&board_m2006[0], &hcan2, 2U, -1) != HAL_OK)
        Error_Handler();
    if (M2006_Init(&board_m2006[1], &hcan2, 3U, -1) != HAL_OK)
        Error_Handler();
    XpDjBoard_H723_ApplyLocalConfig(board_m2006);
    M2006_StartSoftwareZeroCalibration(&board_m2006[0]);
    M2006_StartSoftwareZeroCalibration(&board_m2006[1]);
    if (BspCan_Init() != HAL_OK)
        Error_Handler();
}
void Board_CupTaskStep(void)
{
    BspCan_ProcessRx();
    for (uint8_t i = 0U; i < 2U; i++)
    {
        if (!board_cup_enable)
            M2006_SetTargetDeferred(&board_m2006[i], M2006_MODE_STOP, 0.0f);
        M2006_Service(&board_m2006[i], 0.001f);
        XpDjBoard_H723_SendFeedback(&board_m2006[i]);
    }
    Board_CanStatusStep();
    osDelay(1U);
}
