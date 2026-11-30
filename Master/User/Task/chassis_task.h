#ifndef CHASSIS_TASKT_H
#define CHASSIS_TASKT_H

#include <stdint.h>
#include "cmsis_os2.h"

void Chassis_Task_(void *argument);

typedef struct 
{
    uint8_t path_flag;
}chassis_to_status_t;

#define CHASSIS_STATUS_QUEUE_DEPTH 1U

extern osMessageQueueId_t ChassisToStatus_QueueHandle;

/* 创建底盘 -> 状态任务的队列，重复调用安全；返回 osOK 表示队列可用 */
osStatus_t Chassis_StatusQueueInit(void);

#endif
