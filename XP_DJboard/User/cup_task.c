#include "cup_task.h"
#include "cmsis_os2.h"
#include "my_main.h"
void SuctionCup_Task(void *argument)
{
    (void)argument;
    Board_CupTaskInit();
    for (;;)
    {
        Board_CupTaskStep();
    }
}
