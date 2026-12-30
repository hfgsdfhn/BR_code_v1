#include "chassis.h"
#include "status_task.h"
#include "mins_imu.h"
#include <stddef.h>
#include "dt35.h"
#include "chassis_task.h"
#include "path_follow.h"
#include "path.h"
#include "guangdian.h"
#include "board_can.h"
#include "math.h"
#include "pid.h"
#include <stdlib.h>
 
float leg_pos = 100.0f;
pid_t yaw_pid;
pid_t turn_pid;
pid_t dt35_pid;
pid_t M2006_pid;
float persent = 0.0f;
uint8_t l2_up_flag;
uint8_t l2_down_flag;
static uint8_t leg_up_flag;
static uint8_t leg_down_flag;
static uint8_t chassis_emmergency_stop;
float Angle_Error(float target, float current);
float chassis_pid[4][4] = {
    {2.5f, 0.0f, 0.0f,6.0f}, 
    {1.5f, 0.0f, 0.0f, 6.0f},
    {5.0f, 0.0f, 0.0f, 1.0f},
    {5.0f, 0.1f, 0.0f, 0.4f},
	};
static float joystick_axis_to_unit(int16_t value)
{
    if (value > 100) value = 100;
    if (value < -100) value = -100;
    if(abs(value)<20) value = 0;
    return (float)value / 100.0f;
}

float T_Speed_Control(float current, float target, float step)
{
    if (current < target)
    {
        current += step;

        if (current > target)
        {
            current = target;
        }
    }
    else if (current > target)
    {
        current -= step;

        if (current < target)
        {
            current = target;
        }
    }
    return current;
}

void chassis_init()
{
    init_board();
    PID_Init(&yaw_pid, chassis_pid[0][0], chassis_pid[0][1], chassis_pid[0][2],chassis_pid[0][3], 1.0f);
    PID_Init(&turn_pid, chassis_pid[1][0], chassis_pid[1][1],chassis_pid[1][2],chassis_pid[1][3], 1.0f);
    PID_Init(&dt35_pid, chassis_pid[2][0], chassis_pid[2][1],chassis_pid[2][2], chassis_pid[2][3], 0.0f);
    PID_Init(&M2006_pid, chassis_pid[3][0], chassis_pid[3][1], chassis_pid[3][2], chassis_pid[3][3], 1.0f);
    PathFollow_Init(&br_path[GO_TO_SLOPE],&path_1,PATH_1_SIZE, 0.05f,5.0f,0.5f,0.005f);
    PathFollow_Init(&br_path[TO_NEAR_L1_PUBLIC_BIG_BLOCK],&path_2,PATH_2_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[TO_NEAR_L1_PRIVATE_BIG_BLOCK],&path_3,PATH_3_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[TO_NEAR_L1_PRIVATE_SKY_BLOCK],&path_4,PATH_4_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[TO_NEAR_L1_PUBLIC_SKY_BLOCK],&path_5,PATH_5_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[BACK_TO_HANDOFF_THEN_BALL_PICKUP],&path_6,PATH_6_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF],&path_7,PATH_7_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF],&path_8,PATH_8_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[TO_FIVE_COLOR_STONE_L2_PREP_POINT],&path_9,PATH_9_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[TO_FIVE_COLOR_STONE_PLACE],&path_10,PATH_10_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[GO_L2_NEAR],&path_11,PATH_11_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[GO_L2_FAR],&path_12,PATH_12_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[BACK_L2_NEAR],&path_13,PATH_13_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[BACK_L2_FAR],&path_14,PATH_14_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[L2_N_Tian],&path_L2_N_Tian,L2_N_TIAN_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[L2_F_Tian],&path_L2_F_Tian,L2_F_TIAN_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[TO_L2_Tian],&path_TO_L2_Tian,TO_L2_TIAN_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[QIU_BACK],&path_15,PATH_15_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[L2_OPP_R],&path_L2_OPP_R,L2_OPP_R_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[L2_OPP_L],&path_L2_OPP_L,L2_OPP_L_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[L2_OPP_R_BACK],&path_L2_OPP_R_BACK,L2_OPP_R_BACK_SIZE, 0.05f,5.0f,1.2f,0.005f);
    PathFollow_Init(&br_path[L2_OPP_L_BACK],&path_L2_OPP_L_BACK,L2_OPP_L_BACK_SIZE, 0.05f,5.0f,1.2f,0.005f);
}

float Angle_Error(float target, float current)
{
    float error = target - current;

    while (error > 3.14f)
    {
        error -= 6.28f;
    }

    while (error < -3.14f)
    {
        error += 6.28f;
    }

    return error;
}

void joy_to_mps(send_to_chassis_t *send)    //速度计算
{
    float target_vx;
    float target_vy;
    float target_vw;

    if (send == NULL)
    {
        return;
    }

    if(PA1 == 1)        //快速
    {
        target_vx = joystick_axis_to_unit(send->remote.joy_x) * CHASSIS_JOYSTICK_MAX_LINEAR_MPS;
        target_vy = joystick_axis_to_unit(send->remote.joy_y) * CHASSIS_JOYSTICK_MAX_LINEAR_MPS;
    }
    else
    {            //慢速
        target_vx = joystick_axis_to_unit(send->remote.joy_x) * CHASSIS_JOYSTICK_MAX_LINEAR_MPS_slow;
        target_vy = joystick_axis_to_unit(send->remote.joy_y) * CHASSIS_JOYSTICK_MAX_LINEAR_MPS_slow;
    }
    if (CHASSIS_USE_IMU)
    {
        float target_yaw_step = 0.001f;

        if (send->remote.shoulder_left == 1U)
        {
            send->target_yaw -= target_yaw_step;
        }
        else if (send->remote.shoulder_left == 3U)
        {
            send->target_yaw += target_yaw_step;
        }
        float yaw_error = Angle_Error(send->target_yaw, send->current_yaw);
        if(fabsf(yaw_error) < 1.57f && fabsf(yaw_error) >0.001f) target_vw = PID_Calc(&yaw_pid,yaw_error, 0 , 0.002f);
        else if(fabsf(yaw_error) >=1.57f)                 target_vw = PID_Calc(&turn_pid, yaw_error, 0 , 0.002f);
        else target_vw = 0.0f;
        send->target_speed.vw = T_Speed_Control(send->target_speed.vw, target_vw,CHASSIS_ANGULAR_SPEED_STEP_RAD_S);
    }

    else
    {
        if (send->remote.shoulder_left == 1U)
        {
            target_vw = CHASSIS_SHOULDER_MAX_ANGULAR_RAD_S;
        }
        else if (send->remote.shoulder_left == 3U)
        {
            target_vw = -CHASSIS_SHOULDER_MAX_ANGULAR_RAD_S;
        }
        else
        {
            target_vw = 0.0f;
        } 
           send->target_speed.vw = T_Speed_Control(send->target_speed.vw, target_vw,
                                             CHASSIS_ANGULAR_SPEED_STEP_RAD_S);
    }
    if(PA1 == 1)
    {
        send->target_speed.vx = T_Speed_Control(send->target_speed.vx, target_vx,
                                                 CHASSIS_LINEAR_SPEED_STEP_MPS_FAST);
        send->target_speed.vy = T_Speed_Control(send->target_speed.vy, target_vy,
                                                 CHASSIS_LINEAR_SPEED_STEP_MPS_FAST);
    }
    else
    {
        send->target_speed.vx = T_Speed_Control(send->target_speed.vx, target_vx,
                                                 CHASSIS_LINEAR_SPEED_STEP_MPS);
        send->target_speed.vy = T_Speed_Control(send->target_speed.vy, target_vy,
                                                 CHASSIS_LINEAR_SPEED_STEP_MPS);
    }
}

void key_to_chassis(send_to_chassis_t *send)
{
    static uint16_t previous_held;
    if (send == NULL)
        return;

    const remote_t *state = &send->remote;
    const uint8_t pe0_held = Remote_KeyHeld(state, REMOTE_KEY_PE0) || final_pe0_hold != 0U;
    const uint8_t pe1_held = Remote_KeyHeld(state, REMOTE_KEY_PE1) || final_pe1_hold != 0U;
    uint16_t held = 0U;
    for (unsigned id = REMOTE_KEY_PE2; id < REMOTE_KEY_COUNT; ++id)
        if (Remote_KeyHeld(state, (remote_key_id_t)id))
            held |= (uint16_t)(1U << id);
    const uint16_t released = Remote_Released(&previous_held, held, state->online);

    if (pe0_held == pe1_held)
    {
        send->leg_wheel_speed = 0.0f;
        persent = 0.0f;
    }
    else
    {
        persent += 0.001f;
        if(persent >1.0f) persent = 1.0f;
        send->leg_wheel_speed = (pe1_held ? -CHASSIS_WHEEL_JOG_SPEED_MPS * persent : CHASSIS_WHEEL_JOG_SPEED_MPS * persent);
    }

    if ((released & (1U << REMOTE_KEY_PE6)) != 0U)
    {
        l2_up_flag = 1;
    }

    if ((held & (1U << REMOTE_KEY_PE3)) != 0U)
    {
        leg_up_flag = 1;
    }

    if ((held & (1U << REMOTE_KEY_PE5)) != 0U || final_pe5_trigger != 0U)
    {
        leg_down_flag = 1;       
        final_pe5_trigger = 0U;
    }

    /* 急停保持锁定，收到下一次有效松键后再切换。 */
    if ((released & (1U << REMOTE_KEY_PE4)) != 0U)
    {
        chassis_emmergency_stop = !chassis_emmergency_stop;
    }

    send->chassis_emmergency_stop = chassis_emmergency_stop;
    if ((released & (1U << REMOTE_KEY_PE2)) != 0U)
    {
        l2_down_flag = 1;
    }
    
    if ((released & (1U << REMOTE_KEY_SHOULDER_RIGHT_1)) != 0U)
    {
        send->target_yaw += 1.5708f;
    }
    if ((released & (1U << REMOTE_KEY_SHOULDER_RIGHT_2)) != 0U)
    {
        send->target_yaw += 3.1416f;
    }
    if ((released & (1U << REMOTE_KEY_SHOULDER_RIGHT_3)) != 0U)
    {  
        send->target_yaw -= 1.5708f;
    }
}

void M2006_wheel_ctrl(float speed)
{
    for(int i = 0; i <4 ; i++)
    {
        DJI_Board_Target.wheel_speed_mps[i] = speed;
    }
    Send_Target_Speed(&hfdcan1, DJI_Board_Target.wheel_speed_mps);
}

void set_target_position(float posa,float front, float behind)
{
            DJI_Board_Target.leg_height_mm[0] = posa +front; 
            DJI_Board_Target.leg_height_mm[1] = posa +behind; 
            DJI_Board_Target.leg_height_mm[2] = posa +behind; 
            DJI_Board_Target.leg_height_mm[3] = posa +front; 
    Send_Target_Pos(&hfdcan1, DJI_Board_Target.leg_height_mm);
}

static void leg_up_down()
{
    if(leg_down_flag)
    {
        leg_down_flag = 0;
        l2_up_flag = 0;
        l2_down_flag = 0;
        set_target_position(0.0f,0.0f,0.0f);
    }
    if(leg_up_flag)
    {
        leg_up_flag = 0;
        l2_up_flag = 0;
        l2_down_flag = 0;
        set_target_position(313.0f,2.0f,9.6f);
    }
}

static void l2_leg_auto_up()
{
    if(l2_up_flag == 1 && FRONT_LEG_SENSOR == 0 && BEHIND_WHEEL_SENSOR == 0)
    {
        set_target_position(313.0f,2.0f, 9.6f);  //全抬起来
        l2_up_flag = 2;
    }
    else if(l2_up_flag == 2 && FRONT_LEG_SENSOR == 0 && BEHIND_WHEEL_SENSOR == 1)
    {
        set_target_position(0.0f, 0.0f, 322.6f);
        l2_up_flag = 3;
    }
    else if(l2_up_flag == 3 && BEHIND_WHEEL_SENSOR == 0 && FRONT_LEG_SENSOR == 0)
    {
        set_target_position(0.0f,0.0f,0.0f);
        l2_up_flag = 0;
    }
}

static void l2_leg_auto_down()
{
    if(l2_down_flag == 1 && BEHIND_WHEEL_SENSOR == 1)
    {
        set_target_position(0.0f, 0.0f, 322.6f);
         l2_down_flag = 2;
    }
    if(l2_down_flag == 2 && FRONT_WHEEL_SENSOR == 1)
    {
        set_target_position(313.0f,2.0f, 9.6f);
        l2_down_flag = 0;
    }
}

static uint8_t L2_LEG_MOVING()
{
    for(uint8_t i = 0; i<4 ; i++)
    {
        if(DJI_Board_FeedBack.leg_height_mm[i] >1.0f && DJI_Board_FeedBack.leg_height_mm[i] < 300.0f)    //上下L2时腿只有动的时候才会在这个范围
        {
            return 1;
        }
    }
    return 0;
}
uint8_t is_leg_out()
{
    for(uint8_t i = 0; i<4 ; i++)
    {
        if(DJI_Board_FeedBack.leg_height_mm[i] >1.0f)    //伸出状态
        {
            return 1;
        }
    }
    return 0;
}

void leg_task(chassis_speed_t *chassis_speed,float *leg_wheel_speed)
{
    uint8_t leg_moving = L2_LEG_MOVING();

    if(l2_up_flag && !leg_moving)
    {
        chassis_speed->vy = -CHASSIS_L2_UP_SPEED;
        *leg_wheel_speed = -CHASSIS_L2_UP_SPEED;
    }
    else if(l2_down_flag && !leg_moving)
    {
        chassis_speed->vy = CHASSIS_L2_UP_SPEED;
        *leg_wheel_speed = CHASSIS_L2_UP_SPEED;
    }
    else if((l2_down_flag || l2_up_flag) && leg_moving)
    {
        chassis_speed->vy = 0.0f;
        *leg_wheel_speed = 0.0f;
    }

    leg_up_down();
    l2_leg_auto_up();
    l2_leg_auto_down();
}
