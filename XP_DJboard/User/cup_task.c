#include "cup_task.h"
#include "cmsis_os2.h"
#include "my_main.h"

extern void XpDjBoard_H723_SendFeedback(const m2006_t *motor);

#define BOARD_CUP_DEFAULT_DT_S 0.001f
#define BOARD_CUP_MIN_DT_S 0.0005f
#define BOARD_CUP_MAX_DT_S 0.05f
#define BOARD_CUP_FEEDBACK_PERIOD_MS 10U
static uint32_t cup_last_step_tick;
static uint32_t cup_last_feedback_tick;
static float cup_seconds_per_tick = 0.001f;

void SuctionCup_Task(void *argument)
{
    uint32_t next_tick;

    (void)argument;
    Board_CupTaskInit();
    cup_seconds_per_tick = 1.0f / (float)osKernelGetTickFreq();
    cup_last_step_tick = osKernelGetTickCount();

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
        for (uint8_t i = 0U; i < 1U; i++)
        {
            if (!board_cup_enable)
                M2006_SetTargetDeferred(&board_m2006[i], M2006_MODE_STOP, 0.0f);
            (void)M2006_Update(&board_m2006[i], dt_s);
            if ((uint32_t)(now_tick - cup_last_feedback_tick) >= BOARD_CUP_FEEDBACK_PERIOD_MS)
            {
                XpDjBoard_H723_SendFeedback(&board_m2006[i]);
                cup_last_feedback_tick = now_tick;
            }
        }

        (void)M2006_SendGroup(&hcan2, 1U);

        Board_CanStatusStep();

        next_tick += 1U;
        (void)osDelayUntil(next_tick);
    }
}
