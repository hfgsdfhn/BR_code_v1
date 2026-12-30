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
path_status_t path_status;                                                                                                                                                                                                                                                               
static uint8_t is_l2_up;

osMessageQueueId_t ChassisToStatus_QueueHandle;

bool duikuai(chassis_ctrl_t *s);
bool M2006_Auto_Move(chassis_ctrl_t *status, float target, float *ctrl);
void World_Change(chassis_ctrl_t *send);
void auto_path(chassis_ctrl_t *status);

void Chassis_Task_(void *argument)
{
    uint32_t tick = osKernelGetTickCount();
    const uint32_t period = 2U;
    (void)argument;
    for (;;)
    {
        send_to_chassis_t status;
        if (osMessageQueueGet(Chassis_QueueHandle, &status, NULL, 0U) == osOK)
        {
            chassis_ctrl_t *ctrl = &status.chassis_ctrl;
            if (PC3)
            {
                float joystick_vx = ctrl->target_speed.vx;
                float joystick_vy = ctrl->target_speed.vy;

                auto_path(ctrl);

                if ((fabsf(ctrl->target_speed.vx) < 0.01f) &&
                    (fabsf(ctrl->target_speed.vy) < 0.01f))
                {
                    ctrl->target_speed.vx = joystick_vx;
                    ctrl->target_speed.vy = joystick_vy;
                }
            }
            //腿轮子任务
            leg_task(&ctrl->target_speed, &ctrl->leg_wheel_speed);
            M2006_wheel_ctrl(ctrl->leg_wheel_speed);

            if(ctrl->chassis_emmergency_stop == 1 || (g_br_pose.valid ==0 && PC3))
            {
                chassis_speed_t stop = { .vx = 0.0f, .vy = 0.0f, .vw = 0.0f };
                Chassis_SendSpeed(&hfdcan1, &stop);
            }
            else
            {
                World_Change(ctrl);
                if (PA0 && dt35_data.left_distance/1000.0f <= 0.5f)    ctrl->target_speed.vy = -PID_Calc(&dt35_pid, 0.2f, dt35_data.left_distance/1000.0f,0.002f);
                Chassis_SendSpeed(&hfdcan1, &ctrl->target_speed);
            }
            chassis_data_ = status;
            osMessageQueuePut(ChassisToStatus_QueueHandle, &path_status, 0U, 1U);
        }
        
        tick += period;
        osDelayUntil(tick);
    
    }
}

void World_Change(chassis_ctrl_t *send )
{
    float chassis_vx = send->target_speed.vx;
    float chassis_vy = send->target_speed.vy;
    float sint = sinf(send->current_yaw);
    float cost = cosf(send->current_yaw);
    send->target_speed.vx = chassis_vx * cost - chassis_vy *sint;
    send->target_speed.vy = chassis_vx * sint + chassis_vy *cost;
}

static void auto_path_follow(chassis_ctrl_t *status, path_name_e path)
{
    PathFollow_Calc(&br_path[path], status->pos.x, status->pos.y,
                    &status->target_speed);
    
    if (br_path[path].finished && fabsf(PathFollow_WrapPi((status->current_yaw) - PathFollow_WrapPi(path_status.target_yaw))) < 0.05f)
    {
        path_status.is_path_finish = path;
        path_name = PATH_STATE_NO;
    }
}

void auto_path(chassis_ctrl_t *status)
{

    if (status == NULL)
    {
        return;
    }

    switch (path_name)
    {
        case GO_TO_SLOPE: // 上斜坡路径
            auto_path_follow(status, GO_TO_SLOPE);
            path_status.target_yaw = 1.57f;
            path_status.path_flag  =  STOP_ROLL;
            if(br_path[GO_TO_SLOPE].finished)
            {
                path_status.path_flag = RUN_ROLL;
            }
        break;
        case L1_Public_Di: // 去近的L1公共区放大地块
            auto_path_follow(status, L1_Public_Di);
            path_status.path_flag = RUN_ROLL;
            path_status.target_yaw = PathFollow_GetYaw(&br_path[L1_Public_Di]) + 3.1415f;
        break;
        case L1_Private_Di: // 去近的私有区放大地块
            auto_path_follow(status, L1_Private_Di);
            path_status.target_yaw = 1.57f;
            if(br_path[L1_Private_Di].finished)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case L1_Private_Sky: // 去近的L1私有区放天空块
            auto_path_follow(status, L1_Private_Sky);
            path_status.target_yaw = -1.57f;
            if(br_path[L1_Private_Sky].finished)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case L1_Public_Sky: // 去近的L1公有区放天空块
            auto_path_follow(status, L1_Public_Sky);
            path_status.target_yaw = 1.57f;
            if(br_path[L1_Public_Sky].nearest_index >=4 && fabsf(status->current_yaw - path_status.target_yaw) > 0.5f)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case Get_Ball: //移动到拿球点
            auto_path_follow(status, Get_Ball);
            path_status.target_yaw = 0.0f;
            if(br_path[Get_Ball].nearest_index >=6 && fabsf(status->current_yaw - path_status.target_yaw) > 0.5f)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case Public_Back: // 从近的L1公共区回交接区
            auto_path_follow(status, Public_Back);
            path_status.target_yaw = 1.57f;
            if(br_path[Public_Back].nearest_index >=6 && fabsf(status->current_yaw - path_status.target_yaw) > 0.5f)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case Private_Back: // 从近的L1私有区回交接区
            auto_path_follow(status, Private_Back);
            path_status.target_yaw = -1.57f;
            if(br_path[Private_Back].finished)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case Build_Ball_L1: // 去放五色石，达到准备上L2的点
            auto_path_follow(status, Build_Ball_L1);
            path_status.target_yaw = 1.57f;
            if(br_path[Build_Ball_L1].finished)
            {
                 path_status.path_flag = RUN_ROLL;
            }
            if(path_status.is_path_finish == Build_Ball_L1) path_name = SHANG_L2;
            break;
        case SHANG_L2:
            if(l2_up_flag ==0 && is_l2_up ==0)
            {
                l2_up_flag = 1;
                is_l2_up =1;
            }
            if(l2_up_flag ==0 && is_l2_up ==1 && !is_leg_out())
            {
                path_status.is_path_finish = SHANG_L2;
                path_name = PATH_STATE_NO;
                is_l2_up = 0;
            }
            break;
        case Build_Ball_L2: // 去五色石放置区
            auto_path_follow(status, Build_Ball_L2);
            break;
        case DUI_KUAI_DADI:             //在交接区对大地块
            if(duikuai(status))
            {
                path_status.is_path_finish = DUI_KUAI_OK;
                path_name = PATH_STATE_NO;
            }
            break;

        case GO_L2_NEAR:
            auto_path_follow(status, GO_L2_NEAR);
            path_status.target_yaw = -1.57f;
            if(br_path[GO_L2_NEAR].nearest_index >=1 && fabsf(status->current_yaw - path_status.target_yaw) > 0.5f)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case GO_L2_FAR:
            auto_path_follow(status, GO_L2_FAR);
            path_status.target_yaw = -1.57f;
            if(br_path[GO_L2_FAR].nearest_index >=5 && fabsf(status->current_yaw - path_status.target_yaw) > 0.5f)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case BACK_L2_FAR:
            auto_path_follow(status, BACK_L2_FAR);
            path_status.target_yaw = -1.57f;
            if(br_path[BACK_L2_FAR].nearest_index >=1 && fabsf(status->current_yaw - path_status.target_yaw) > 0.5f)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case BACK_L2_NEAR:
            auto_path_follow(status, BACK_L2_NEAR);
            path_status.target_yaw = 1.57f;
            if(br_path[BACK_L2_NEAR].nearest_index >=1 && fabsf(status->current_yaw - path_status.target_yaw) > 0.5f)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case L2_N_Tian:
            auto_path_follow(status, L2_N_Tian);
            path_status.target_yaw = 3.14f;
            if(br_path[L2_N_Tian].nearest_index >=1 && fabsf(status->current_yaw - path_status.target_yaw) > 0.5f)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case L2_F_Tian:
            auto_path_follow(status, L2_F_Tian);
            path_status.target_yaw = 0.0f;
            if(br_path[L2_F_Tian].nearest_index >=1 && fabsf(status->current_yaw - path_status.target_yaw) > 0.5f)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case TO_L2_Tian:
            auto_path_follow(status, TO_L2_Tian);
            path_status.target_yaw = 1.57f;
            if(br_path[TO_L2_Tian].nearest_index >=1 && fabsf(status->current_yaw - path_status.target_yaw) > 0.5f)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case QIU_BACK: // 放完球后返回
            auto_path_follow(status, QIU_BACK);
            path_status.target_yaw = 1.57f;
            if(br_path[QIU_BACK].nearest_index >=1 && fabsf(status->current_yaw - path_status.target_yaw) > 0.5f)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case L2_OPP_R: // 二层右侧对位路径
            auto_path_follow(status, L2_OPP_R);
            path_status.target_yaw = -1.57f;
            if(br_path[L2_OPP_R].nearest_index >=3 && fabsf(status->current_yaw - path_status.target_yaw) > 0.5f)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case L2_OPP_L: // 二层左侧对位路径
            auto_path_follow(status, L2_OPP_L);
            path_status.target_yaw = -1.57f;
            if(br_path[L2_OPP_L].nearest_index >=3 && fabsf(status->current_yaw - path_status.target_yaw) > 0.5f)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case L2_OPP_R_BACK: // 二层右侧对位返回路径
            auto_path_follow(status, L2_OPP_R_BACK);
            path_status.target_yaw = 1.57f;
            if(br_path[L2_OPP_R_BACK].nearest_index >=4 && fabsf(status->current_yaw - path_status.target_yaw) > 0.5f)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case L2_OPP_L_BACK: // 二层左侧对位返回路径
            auto_path_follow(status, L2_OPP_L_BACK);
            path_status.target_yaw = 1.57f;
            if(br_path[L2_OPP_L_BACK].nearest_index >=4 && fabsf(status->current_yaw - path_status.target_yaw) > 0.5f)
            {
                path_status.path_flag = RUN_ROLL;
            }
            break;
        case PATH_STATE_NO: // 当前路径 清空标志位
        {
            path_status.path_flag = STOP_ROLL;
            path_status.is_path_finish = PATH_STATE_NO;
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

bool duikuai(chassis_ctrl_t *s)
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

bool M2006_Auto_Move(chassis_ctrl_t *status,float target, float *ctrl)
{
     *ctrl = PID_Calc(&M2006_pid,target,status->pos.y,0.002f);
    if(fabsf(status->pos.y - target) <= 0.01) return 1;
    else return 0;
}