#include "cup_task.h"
#include "cmsis_os2.h"
#include "my_main.h"

extern void XpDjBoard_H723_SendFeedback(const m2006_t *motor);

#define BOARD_CUP_DEFAULT_DT_S 0.001f
#define BOARD_CUP_MIN_DT_S 0.0005f
#define BOARD_CUP_MAX_DT_S 0.05f
#define BOARD_CAN2_STARTUP_DELAY_MS 500U
#define BOARD_CAN2_READY_STABLE_CYCLES 100U
static uint32_t cup_last_step_tick;
static float cup_seconds_per_tick = 0.001f;
static uint16_t cup_can2_ready_cycles;
static uint32_t cup_can2_startup_deadline_tick;

void SuctionCup_Task(void *argument)
{
    uint32_t next_tick;

    (void)argument;
    Board_CupTaskInit();
    cup_seconds_per_tick = 1.0f / (float)osKernelGetTickFreq();
    cup_last_step_tick = osKernelGetTickCount();
    cup_can2_startup_deadline_tick = HAL_GetTick() + BOARD_CAN2_STARTUP_DELAY_MS;

    next_tick = osKernelGetTickCount();
    for (;;)
    {
        uint32_t now_tick = osKernelGetTickCount();
        float dt_s = (float)(uint32_t)(now_tick - cup_last_step_tick) * cup_seconds_per_tick;

        cup_last_step_tick = now_tick;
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

        if ((int32_t)(HAL_GetTick() - cup_can2_startup_deadline_tick) >= 0 &&
            board_m2006[0].feedback_online && board_m2006[1].feedback_online &&
            can2_rx_202_count >= 10U && can2_rx_203_count >= 10U)
        {
            if (cup_can2_ready_cycles < BOARD_CAN2_READY_STABLE_CYCLES)
                cup_can2_ready_cycles++;
        }
        else
        {
            cup_can2_ready_cycles = 0U;
        }

        if (cup_can2_ready_cycles >= BOARD_CAN2_READY_STABLE_CYCLES)
        {
            if (M2006_SendGroup(&hcan2, 1U))
            {
                M2006_MarkZeroDriveSent(&board_m2006[0]);
                M2006_MarkZeroDriveSent(&board_m2006[1]);
            }
        }
        else
            can2_tx_200_skipped_no_feedback_count++;

        Board_CanStatusStep();

        next_tick += 1U;
        (void)osDelayUntil(next_tick);
    }
}
