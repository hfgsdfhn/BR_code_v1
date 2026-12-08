#include "cup_task.h"
#include "cmsis_os2.h"
#include "my_main.h"

extern void XpDjBoard_H723_SendFeedback(const m2006_t *motor);
extern void XpDjBoard_H723_SendJ4310Feedback(const j4310_t *motor);

void SuctionCup_Task(void *argument)
{
    uint32_t next_tick;

    (void)argument;
    Board_CupTaskInit();
    const uint32_t period_ticks = (osKernelGetTickFreq() * 2U + 999U) / 1000U;

    next_tick = osKernelGetTickCount();
    for (;;)
    {
        BspCan_ProcessRx();
        BspCan_UpdateRates();
        for (uint8_t i = 0U; i < 2U; i++)
        {
            if (!board_cup_enable)
                M2006_SetTargetDeferred(&board_m2006[i], M2006_MODE_STOP, 0.0f);
            (void)M2006_Update(&board_m2006[i], M2006_TARGET_UPDATE_PERIOD_S);
            XpDjBoard_H723_SendFeedback(&board_m2006[i]);
        }

        J4310_Service(&board_j4310, 0.0f, HAL_GetTick());
        Board_CupStartupStep();
        XpDjBoard_H723_SendJ4310Feedback(&board_j4310);
        (void)M2006_SendGroup(&hcan2, 1U);

        Board_CanStatusStep();

        next_tick += period_ticks;
        (void)osDelayUntil(next_tick);
    }
}
