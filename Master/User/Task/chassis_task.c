#include "chassis_task.h"
#include "status_task.h"
#include "chassis.h"
#include "path_follow.h"
#include "math.h"
#include "board_can.h"
#include "mins_imu.h"
#include "fdcan.h"
send_to_chassis_t chassis_data_;
chassis_to_status_t chassis_status;
uint8_t dji_flag = 1;   //调试用
uint8_t path_to_xiepo_flag = 0;

osMessageQueueId_t ChassisToStatus_QueueHandle;

osStatus_t Chassis_StatusQueueInit(void)
{
    if (ChassisToStatus_QueueHandle == NULL)
    {
        ChassisToStatus_QueueHandle = osMessageQueueNew(1,
                                                        sizeof(chassis_to_status_t), NULL);
    }
    return (ChassisToStatus_QueueHandle != NULL) ? osOK : osError;
}


void World_Change(send_to_chassis_t *send);
void Chassis_Task_(void *argument)
{
    uint32_t tick = osKernelGetTickCount();
    const uint32_t period = 2U;
    (void)argument;
    (void)Chassis_StatusQueueInit();
    for (;;)
    {
        send_to_chassis_t status;
        if (osMessageQueueGet(Chassis_QueueHandle, &status, NULL, 0U) == osOK)
        {
            if(PC3)
            {
                chassis_status.path_flag = PathFollow_Calc(&path_to_xiepo,status.leida.x,status.leida.y,&status.target_speed) ? 1U : 0U;
            }
            else
            {
                chassis_status.path_flag = 0U;
            }

            //腿轮子任务
            leg_task(&status.target_speed, &status.leg_wheel_speed);
            M2006_wheel_ctrl(status.leg_wheel_speed);

            //底盘任务
            if(status.chassis_emmergency_stop == 0)
            {
                World_Change(&status);
                if (PA0 && dt35_data.left_distance/1000.0f <= 0.5f)    status.target_speed.vy = -PID_Calc(&dt35_pid, 0.2f, dt35_data.left_distance/1000.0f,0.002f);
                Chassis_SendSpeed(&hfdcan1, &status.target_speed);
            }
            else 
            {
                chassis_speed_t stop = { .vx = 0.0f, .vy = 0.0f, .vw = 0.0f };
                Chassis_SendSpeed(&hfdcan1, &stop);
            }
            osMessageQueuePut(ChassisToStatus_QueueHandle, &chassis_status, 0U, 0U);

            // if(dji_flag)
            // {
            //     dji_flag = 0U;
            //     SmallBoard_Send_PID(&hfdcan1, 0U, DJI_Board_Target.PID_K[0][0], DJI_Board_Target.PID_K[0][1], DJI_Board_Target.PID_K[0][2]);
            //     SmallBoard_Send_PID(&hfdcan1, 1U, DJI_Board_Target.PID_K[1][0], DJI_Board_Target.PID_K[1][1], DJI_Board_Target.PID_K[1][2]);
            //     SmallBoard_Send_PID(&hfdcan1, 2U, DJI_Board_Target.PID_K[2][0], DJI_Board_Target.PID_K[2][1], DJI_Board_Target.PID_K[2][2]);
            // }
        }
        tick += period;
        osDelayUntil(tick);
    }
}

void World_Change(send_to_chassis_t *send)
{
    float chassis_vx = send->target_speed.vx;
    float chassis_vy = send->target_speed.vy;
    float sint = sinf(send->current_yaw);
    float cost = cosf(send->current_yaw);
    send->target_speed.vx = chassis_vx * cost - chassis_vy *sint;
    send->target_speed.vy = chassis_vx * sint + chassis_vy *cost;
}