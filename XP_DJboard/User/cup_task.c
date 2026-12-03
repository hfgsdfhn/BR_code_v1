#include "cup_task.h"
#include "cmsis_os2.h"
#include "my_main.h"
void SuctionCup_Task(void *argument)
{
    uint32_t next_tick;

    (void)argument;
    Board_CupTaskInit();
    next_tick = osKernelGetTickCount();
    for (;;)
    {
        Board_CupTaskStep();
        next_tick += 1U; /* 1ms 控制周期：0x200 命令帧 1kHz，和手动测试/电调要求一致 */
        (void)osDelayUntil(next_tick);
    }
}
