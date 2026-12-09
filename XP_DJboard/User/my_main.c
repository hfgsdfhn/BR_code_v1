#include "my_main.h"
#include "can.h"
#include "gpio.h"
#include <math.h>

extern void XpDjBoard_H723_OnHostFrame(const can_frame_t *frame, m2006_t motors[2]);
extern void XpDjBoard_H723_OnJ4310HostFrame(const can_frame_t *frame, j4310_t *motor);
extern void XpDjBoard_H723_ApplyLocalConfig(m2006_t motors[2]);

m2006_t board_m2006[2];
j4310_t board_j4310;
volatile uint8_t board_cup_enable = 1U;

#define BOARD_CAN_HOST_TIMEOUT_MS 100U
#define BOARD_CAN_ERROR_PULSE_MS 1000U

static uint32_t board_last_host_frame_tick;
static uint32_t board_can_error_until_tick;
static bool board_can_error_active;
static bool board_host_frame_seen;
static bool board_j4310_zero_request_sent;
static bool board_j4310_zero_command_seen;
static uint32_t board_j4310_zero_command_tick;
static bool board_m2006_id2_hold_applied;
static bool board_j4310_hold_applied;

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
    XpDjBoard_H723_OnJ4310HostFrame(frame, &board_j4310);
    if (frame->hcan == &hcan2)
    {
        (void)M2006_OnFrame(&board_m2006[0], frame);
        (void)M2006_OnFrame(&board_m2006[1], frame);
        (void)J4310_OnFrame(&board_j4310, frame);
    }
}

void My_Main(void)
{
}

bool Board_CupJ4310StartupLock(void)
{
    return board_j4310.startup_hold_pending || board_j4310.set_zero_position_request != 0U ||
           !board_j4310_zero_command_seen;
}

void Board_CupStartupStep(void)
{
    uint32_t now = HAL_GetTick();

    if (!board_m2006[0].startup_zero_complete && !board_m2006[0].startup_zero_calibrating)
        M2006_StartSoftwareZeroCalibration(&board_m2006[0]);

    if (board_j4310.feedback.received && board_j4310.feedback.state == J4310_STATE_ENABLED &&
        board_j4310.startup_hold_pending && !board_j4310.set_zero_position_request)
    {
        board_j4310.mode = J4310_MODE_MIT;
        board_j4310.target_position_rad = 0.0f;
        board_j4310.target_speed_rad_s = 0.0f;
        board_j4310.trajectory_start_rad = board_j4310.feedback.position_rad;
        board_j4310.reference_position_rad = board_j4310.feedback.position_rad;
        board_j4310.reference_speed_rad_s = board_j4310.feedback.speed_rad_s;
        board_j4310.trajectory_pending = fabsf(board_j4310.feedback.position_rad) > J4310_TRAJECTORY_EPSILON_RAD;
        board_j4310.trajectory_active = false;
        board_j4310.startup_hold_pending = false;
    }

    if (!board_j4310_zero_command_seen && !board_j4310_hold_applied)
        J4310_SetTargetMIT(&board_j4310, J4310_MODE_MIT, 0.0f, 0.0f);

    if (board_m2006[0].startup_zero_complete && !board_m2006_id2_hold_applied)
    {
        M2006_SetTargetDeferred(&board_m2006[0], M2006_MODE_POSITION, 5.0f);
        board_m2006_id2_hold_applied = true;
    }

    if (!board_j4310_zero_request_sent && board_j4310.feedback.received &&
        board_j4310.feedback.state == J4310_STATE_ENABLED &&
        !board_j4310.startup_hold_pending && !board_j4310.trajectory_pending &&
        !board_j4310.trajectory_active &&
        fabsf(board_j4310.feedback.position_rad) <= J4310_ZERO_POSITION_TOLERANCE_RAD)
    {
        board_j4310.set_zero_position_request = 1U;
        board_j4310_zero_request_sent = true;
    }

    if (board_j4310_zero_request_sent && !board_j4310_zero_command_seen &&
        board_j4310.zero_command_sent)
    {
        board_j4310_zero_command_seen = true;
        board_j4310_zero_command_tick = now;
    }

    if (board_j4310_zero_command_seen && !board_j4310.startup_hold_pending &&
        board_j4310.set_zero_position_request == 0U && board_j4310.feedback.received &&
        board_j4310.feedback.state == J4310_STATE_ENABLED && !board_j4310_hold_applied)
    {
        J4310_SetTargetMIT(&board_j4310, J4310_MODE_MIT, 0.0f, 5.0f);
        board_j4310_hold_applied = true;
    }

    if (board_j4310_zero_command_seen && !board_m2006[1].startup_zero_calibrating &&
        !board_m2006[1].startup_zero_complete &&
        (uint32_t)(now - board_j4310_zero_command_tick) >= 500U)
    {
        M2006_StartSoftwareZeroCalibration(&board_m2006[1]);
    }
}
void Board_CupTaskInit(void)
{
    if (!BspCan_RxQueueInit())
        Error_Handler();
    if (M2006_Init(&board_m2006[0], &hcan2, 2U, -1) != HAL_OK)
        Error_Handler();
    if (M2006_Init(&board_m2006[1], &hcan2, 3U, -1) != HAL_OK)
        Error_Handler();
    if (J4310_Init(&board_j4310, &hcan2, 6U, -1) != HAL_OK)
        Error_Handler();

    /* DM-J4310 不参与 PA4 零点复位，上电直接进入 MIT 并保持 0 度。 */
    J4310_SetTargetMIT(&board_j4310, J4310_MODE_MIT, 0.0f, 0.0f);

    XpDjBoard_H723_ApplyLocalConfig(board_m2006);
    M2006_StartSoftwareZeroCalibration(&board_m2006[0]);
    (void)BspCan_Init();
}
