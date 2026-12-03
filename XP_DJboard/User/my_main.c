#include "my_main.h"
#include "can.h"
#include "cmsis_os2.h"
#include "gpio.h"

extern void XpDjBoard_H723_OnHostFrame(const can_frame_t *frame, m2006_t motors[2]);
extern void XpDjBoard_H723_ApplyLocalConfig(m2006_t motors[2]);
extern void XpDjBoard_H723_SendFeedback(const m2006_t *motor);

m2006_t board_m2006[2];
volatile uint8_t board_cup_enable = 1U;

#define BOARD_CAN2_STARTUP_DELAY_MS 500U
#define BOARD_CAN_HOST_TIMEOUT_MS 100U
#define BOARD_CAN_ERROR_PULSE_MS 1000U
#define BOARD_CUP_DEFAULT_DT_S 0.001f
#define BOARD_CUP_MIN_DT_S 0.0005f
#define BOARD_CUP_MAX_DT_S 0.05f
#define BOARD_CAN2_READY_STABLE_CYCLES 100U

static uint32_t board_last_host_frame_tick;
static uint32_t board_last_step_tick;
static float board_seconds_per_tick = 0.001f;
static uint32_t board_can_error_until_tick;
static bool board_can_error_active;
static bool board_host_frame_seen;
static uint16_t board_can2_ready_cycles;
static uint32_t board_can2_startup_deadline_tick;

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
    board_seconds_per_tick = 1.0f / (float)osKernelGetTickFreq();
    board_last_step_tick = osKernelGetTickCount();

    if (BspCan_Init() != HAL_OK)
        Error_Handler();

    /* Keep CAN reception active immediately, but hold motor current commands
       until the motor power stages and CAN transceivers have settled. */
    board_can2_startup_deadline_tick = HAL_GetTick() + BOARD_CAN2_STARTUP_DELAY_MS;
}

void Board_CupTaskStep(void)
{
    uint32_t now_tick = osKernelGetTickCount();
    float dt_s = (float)(uint32_t)(now_tick - board_last_step_tick) * board_seconds_per_tick;

    board_last_step_tick = now_tick;
    if ((dt_s < BOARD_CUP_MIN_DT_S) || (dt_s > BOARD_CUP_MAX_DT_S))
        dt_s = BOARD_CUP_DEFAULT_DT_S;

    BspCan_ProcessRx();
    BspCan_UpdateRates();
    for (uint8_t i = 0U; i < 2U; i++)
    {
        if (!board_cup_enable)
            M2006_SetTargetDeferred(&board_m2006[i], M2006_MODE_STOP, 0.0f);
        (void)M2006_Update(&board_m2006[i], dt_s);
        XpDjBoard_H723_SendFeedback(&board_m2006[i]);
    }

    /* Wait for a motor feedback frame before transmitting 0x200. This avoids
       filling the CAN2 mailboxes while the motor controllers are booting. */
    if ((int32_t)(HAL_GetTick() - board_can2_startup_deadline_tick) >= 0 &&
        board_m2006[0].feedback_online && board_m2006[1].feedback_online &&
        can2_rx_202_count >= 10U && can2_rx_203_count >= 10U)
    {
        if (board_can2_ready_cycles < BOARD_CAN2_READY_STABLE_CYCLES)
            board_can2_ready_cycles++;
    }
    else
    {
        board_can2_ready_cycles = 0U;
    }

    if (board_can2_ready_cycles >= BOARD_CAN2_READY_STABLE_CYCLES)
        (void)M2006_SendGroup(&hcan2, 1U);
    else
        can2_tx_200_skipped_no_feedback_count++;

    Board_CanStatusStep();
}
