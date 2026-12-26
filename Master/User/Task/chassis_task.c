#include "chassis_task.h"
#include "status_task.h"                            
#include "guangdian.h"                      
#include "chassis.h"                                                                                                                                                                                                                                                
#include "path_follow.h"                                                                                                                                                                                                                                                                                                                                                                                                                               
#include "math.h"                                                                                                                                                                                                                                                                                                                   
#include "br_protocol.h"                                                                                                                                                                                                                          
#include "board_can.h"                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                         
#include "mins_imu.h"                                                                                                                                                                                                                                                                     
#include "fdcan.h"                                                                                                                                                                                                                                                                  

send_to_chassis_t chassis_data_;                                                                                                                                                                                                                                                
chassis_to_status_t chassis_status;                                                                                                                                                                                                                                                               
static uint8_t is_l2_up;
static uint8_t is_l2_down;
uint8_t dji_flag = 1;   //调试用                                                                                                                                                                                                                                                

osMessageQueueId_t ChassisToStatus_QueueHandle;

osStatus_t Chassis_StatusQueueInit(void)
{                   
    if (ChassisToStatus_QueueHandle == NULL)
    {                           
        ChassisToStatus_QueueHandle = osMessageQueueNew(1,sizeof(chassis_to_status_t), NULL);           
    }
    return (ChassisToStatus_QueueHandle != NULL) ? osOK : osError;
}

bool duikuai(send_to_chassis_t *s);
bool M2006_Auto_Move(send_to_chassis_t *status, float target, float *ctrl);
void World_Change(send_to_chassis_t *send);
void auto_path(send_to_chassis_t *status);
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
            if (PC3)
            {
                float joystick_vx = status.target_speed.vx;
                float joystick_vy = status.target_speed.vy;

                auto_path(&status);

                if ((fabsf(status.target_speed.vx) < 0.01f) &&
                    (fabsf(status.target_speed.vy) < 0.01f))
                {
                    status.target_speed.vx = joystick_vx;
                    status.target_speed.vy = joystick_vy;
                }
            }
            //腿轮子任务
            leg_task(&status.target_speed, &status.leg_wheel_speed);
            M2006_wheel_ctrl(status.leg_wheel_speed);

            if(status.chassis_emmergency_stop == 1 || (g_br_pose.valid ==0 && PC3))
            {
                chassis_speed_t stop = { .vx = 0.0f, .vy = 0.0f, .vw = 0.0f };
                Chassis_SendSpeed(&hfdcan1, &stop);
            }
            else
            {
                World_Change(&status);
                if (PA0 && dt35_data.left_distance/1000.0f <= 0.5f)    status.target_speed.vy = -PID_Calc(&dt35_pid, 0.2f, dt35_data.left_distance/1000.0f,0.002f);
                Chassis_SendSpeed(&hfdcan1, &status.target_speed);
            }
            chassis_data_ = status;
            if (osMessageQueuePut(ChassisToStatus_QueueHandle, &chassis_status, 0U, 1U) == osOK)
            {

            }
        }
        tick += period;
        osDelayUntil(tick);
    
    }
}
void World_Change(send_to_chassis_t *send )
{
    float chassis_vx = send->target_speed.vx;
    float chassis_vy = send->target_speed.vy;
    float sint = sinf(send->current_yaw);
    float cost = cosf(send->current_yaw);
    send->target_speed.vx = chassis_vx * cost - chassis_vy *sint;
    send->target_speed.vy = chassis_vx * sint + chassis_vy *cost;
}

static void auto_path_follow(send_to_chassis_t *status, path_name_e path)
{
    PathFollow_Calc(&br_path[path], status->pos.x, status->pos.y,
                    &status->target_speed);
    
    if (br_path[path].finished && fabsf(PathFollow_WrapPi((status->current_yaw) - PathFollow_WrapPi(chassis_status.target_yaw))) < 0.05f)
    {
        chassis_status.is_path_finish = path;
        path_name = PATH_STATE_NO;
    }
}

void auto_path(send_to_chassis_t *status)
{

    if (status == NULL)
    {
        return;
    }

    switch (path_name)
    {
        case GO_TO_SLOPE: // 上斜坡路径
            auto_path_follow(status, GO_TO_SLOPE);
            chassis_status.target_yaw = 1.57f;
            chassis_status.path_flag  =  STOP_ROLL;
            if(br_path[GO_TO_SLOPE].finished)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
        break;
        case TO_NEAR_L1_PUBLIC_BIG_BLOCK: // 去近的L1公共区放大地块
            auto_path_follow(status, TO_NEAR_L1_PUBLIC_BIG_BLOCK);
            chassis_status.path_flag = RUN_ROLL;
            chassis_status.target_yaw = PathFollow_GetYaw(&br_path[TO_NEAR_L1_PUBLIC_BIG_BLOCK]) + 3.1415f;
        break;
        case TO_NEAR_L1_PRIVATE_BIG_BLOCK: // 去近的私有区放大地块
            auto_path_follow(status, TO_NEAR_L1_PRIVATE_BIG_BLOCK);
            chassis_status.target_yaw = 1.57f;
            if(br_path[TO_NEAR_L1_PRIVATE_BIG_BLOCK].finished)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case TO_NEAR_L1_PRIVATE_SKY_BLOCK: // 去近的L1私有区放天空块
            auto_path_follow(status, TO_NEAR_L1_PRIVATE_SKY_BLOCK);
            chassis_status.target_yaw = -1.57f;
            if(br_path[TO_NEAR_L1_PRIVATE_SKY_BLOCK].finished)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case TO_NEAR_L1_PUBLIC_SKY_BLOCK: // 去近的L1公有区放天空块
            auto_path_follow(status, TO_NEAR_L1_PUBLIC_SKY_BLOCK);
            chassis_status.target_yaw = 1.5708f;
            if(br_path[TO_NEAR_L1_PUBLIC_SKY_BLOCK].nearest_index >=4 && fabsf(status->current_yaw - chassis_status.target_yaw) > 0.5f)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case BACK_TO_HANDOFF_THEN_BALL_PICKUP: //移动到拿球点
            auto_path_follow(status, BACK_TO_HANDOFF_THEN_BALL_PICKUP);
            chassis_status.target_yaw = 0.0f;
            if(br_path[BACK_TO_HANDOFF_THEN_BALL_PICKUP].nearest_index >=6 && fabsf(status->current_yaw - chassis_status.target_yaw) > 0.5f)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF: // 从近的L1公共区回交接区
            auto_path_follow(status, BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF);
            chassis_status.target_yaw = 1.57f;
            if(br_path[BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF].nearest_index >=6 && fabsf(status->current_yaw - chassis_status.target_yaw) > 0.5f)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF: // 从近的L1私有区回交接区
            auto_path_follow(status, BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF);
            chassis_status.target_yaw = -1.57f;
            if(br_path[BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF].finished)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case TO_FIVE_COLOR_STONE_L2_PREP_POINT: // 去放五色石，达到准备上L2的点
            auto_path_follow(status, TO_FIVE_COLOR_STONE_L2_PREP_POINT);
            chassis_status.target_yaw = 1.57f;
            if(br_path[TO_FIVE_COLOR_STONE_L2_PREP_POINT].finished)
            {
                 chassis_status.path_flag = RUN_ROLL;
            }
            if(chassis_status.is_path_finish == TO_FIVE_COLOR_STONE_L2_PREP_POINT) path_name = SHANG_L2;
            break;
        case SHANG_L2:
            if(l2_up_flag ==0 && is_l2_up ==0)
            {
                l2_up_flag = 1;
                is_l2_up =1;
            }
            if(l2_up_flag ==0 && is_l2_up ==1 && !is_leg_out())
            {
                chassis_status.is_path_finish = SHANG_L2;
                path_name = PATH_STATE_NO;
                is_l2_up = 0;
            }
            break;
        case TO_FIVE_COLOR_STONE_PLACE: // 去五色石放置区
            auto_path_follow(status, TO_FIVE_COLOR_STONE_PLACE);
            break;
        case DUI_KUAI_DADI:             //在交接区对大地块
            if(duikuai(status))
            {
                chassis_status.is_path_finish = DUI_KUAI_OK;
                path_name = PATH_STATE_NO;
            }
            break;

        case GO_L2_NEAR:
            auto_path_follow(status, GO_L2_NEAR);
            chassis_status.target_yaw = -1.57f;
            if(br_path[GO_L2_NEAR].nearest_index >=1 && fabsf(status->current_yaw - chassis_status.target_yaw) > 0.5f)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case GO_L2_FAR:
            auto_path_follow(status, GO_L2_FAR);
            chassis_status.target_yaw = -1.57f;
            if(br_path[GO_L2_FAR].nearest_index >=5 && fabsf(status->current_yaw - chassis_status.target_yaw) > 0.5f)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case BACK_L2_FAR:
            auto_path_follow(status, BACK_L2_FAR);
            chassis_status.target_yaw = -1.57f;
            if(br_path[BACK_L2_FAR].nearest_index >=1 && fabsf(status->current_yaw - chassis_status.target_yaw) > 0.5f)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case BACK_L2_NEAR:
            auto_path_follow(status, BACK_L2_NEAR);
            chassis_status.target_yaw = 1.57f;
            if(br_path[BACK_L2_NEAR].nearest_index >=1 && fabsf(status->current_yaw - chassis_status.target_yaw) > 0.5f)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case L2_N_Tian:
            auto_path_follow(status, L2_N_Tian);
            chassis_status.target_yaw = 3.14f;
            if(br_path[L2_N_Tian].nearest_index >=1 && fabsf(status->current_yaw - chassis_status.target_yaw) > 0.5f)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case L2_F_Tian:
            auto_path_follow(status, L2_F_Tian);
            chassis_status.target_yaw = 0.0f;
            if(br_path[L2_F_Tian].nearest_index >=1 && fabsf(status->current_yaw - chassis_status.target_yaw) > 0.5f)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case TO_L2_Tian:
            auto_path_follow(status, TO_L2_Tian);
            chassis_status.target_yaw = 1.57f;
            if(br_path[TO_L2_Tian].nearest_index >=1 && fabsf(status->current_yaw - chassis_status.target_yaw) > 0.5f)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case QIU_BACK: // 放完球后返回
            auto_path_follow(status, QIU_BACK);
            chassis_status.target_yaw = 1.57f;
            if(br_path[QIU_BACK].nearest_index >=1 && fabsf(status->current_yaw - chassis_status.target_yaw) > 0.5f)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case L2_OPP_R: // 二层右侧对位路径
            auto_path_follow(status, L2_OPP_R);
            chassis_status.target_yaw = -1.57f;
            if(br_path[L2_OPP_R].nearest_index >=3 && fabsf(status->current_yaw - chassis_status.target_yaw) > 0.5f)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case L2_OPP_L: // 二层左侧对位路径
            auto_path_follow(status, L2_OPP_L);
            chassis_status.target_yaw = -1.57f;
            if(br_path[L2_OPP_L].nearest_index >=3 && fabsf(status->current_yaw - chassis_status.target_yaw) > 0.5f)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case L2_OPP_R_BACK: // 二层右侧对位返回路径
            auto_path_follow(status, L2_OPP_R_BACK);
            chassis_status.target_yaw = 1.57f;
            if(br_path[L2_OPP_R_BACK].nearest_index >=4 && fabsf(status->current_yaw - chassis_status.target_yaw) > 0.5f)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case L2_OPP_L_BACK: // 二层左侧对位返回路径
            auto_path_follow(status, L2_OPP_L_BACK);
            chassis_status.target_yaw = 1.57f;
            if(br_path[L2_OPP_L_BACK].nearest_index >=4 && fabsf(status->current_yaw - chassis_status.target_yaw) > 0.5f)
            {
                chassis_status.path_flag = RUN_ROLL;
            }
            break;
        case PATH_STATE_NO: // 当前路径 清空标志位
        {
            chassis_status.path_flag = STOP_ROLL;
            chassis_status.is_path_finish = PATH_STATE_NO;
            uint16_t i;
            for (i = 0U; i < br_path_count; i++)
            {
                PathFollow_Reset(&br_path[i]);
            }
            break;
        }
        default:
            break;
    }
}

bool duikuai(send_to_chassis_t *s)
{
    static float duikuai_command_vx = 0.0f;
    static uint8_t state = 0;
    if (RIGTH_JIGUANG && state != 2)
    {
        duikuai_command_vx = T_Speed_Control(duikuai_command_vx, 0.2f, 0.025f);
        state = 1;
    }
    else if (LEFT_JIGUANG && state != 1)
    {
        duikuai_command_vx = T_Speed_Control(duikuai_command_vx, -0.2f, 0.025f);
        state = 2;
    }
    else
    {
        duikuai_command_vx = 0.0f;
        state = 0;
        return true;   //对块完成
    }

    s->target_speed.vx = duikuai_command_vx;
    return false;  //对块没完成
}

bool M2006_Auto_Move(send_to_chassis_t *status,float target, float *ctrl)
{
     *ctrl = PID_Calc(&M2006_pid,target,status->pos.y,0.002f);
    if(fabsf(status->pos.y - target) <= 0.01) return 1;
    else return 0;
}