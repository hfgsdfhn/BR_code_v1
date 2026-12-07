#ifndef CHASSIS_TASKT_H
#define CHASSIS_TASKT_H

#include <stdint.h>
#include "path_follow.h"
#include "cmsis_os2.h"

void Chassis_Task_(void *argument);

typedef enum
{
    STOP_ROLL = 0,
    RUN_ROLL ,
    DIKUAI_OK,
}path_flag_e;

typedef struct
{
    path_flag_e path_flag;
    path_name_e is_path_finish;
    float target_yaw;
}chassis_to_status_t;

#define CHASSIS_STATUS_QUEUE_DEPTH 1U

extern osMessageQueueId_t ChassisToStatus_QueueHandle;
extern chassis_to_status_t chassis_status;

osStatus_t Chassis_StatusQueueInit(void);

#endif
