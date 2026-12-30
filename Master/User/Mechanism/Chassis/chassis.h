#ifndef CHASSIS_H
#define CHASSIS_H
#include "pid.h"
#include "remote.h"
#include "stdint.h"

#define CHASSIS_WHEEL_JOG_SPEED_MPS 0.5f
#define CHASSIS_USE_IMU 1
#define CHASSIS_JOYSTICK_MAX_LINEAR_MPS       1.5f
#define CHASSIS_JOYSTICK_MAX_LINEAR_MPS_slow       0.4f
#define CHASSIS_SHOULDER_MAX_ANGULAR_RAD_S    2.0f
#define CHASSIS_CONTROL_PERIOD_S              0.002f
#define CHASSIS_RAD_TO_DEG                    57.2957795f
#define CHASSIS_JOYSTICK_CENTER               8
#define CHASSIS_JOYSTICK_DEADBAND             1
#define CHASSIS_LINEAR_SPEED_STEP_MPS         0.002f
#define CHASSIS_LINEAR_SPEED_STEP_MPS_FAST         0.008f
#define CHASSIS_ANGULAR_SPEED_STEP_RAD_S      0.020f
#define CHASSIS_L2_UP_SPEED                   0.4f

#define M3508_LEG_MOTOR_ID_MIN 5U
#define M3508_LEG_MOTOR_ID_MAX 8U

#define FRONT_LEG_SENSOR    gpio_pa8
#define BEHIND_LEG_SENSOR   gpio_pc9
#define BEHIND_WHEEL_SENSOR    gpio_pc8
#define FRONT_WHEEL_SENSOR FRONT_LEG_SENSOR

typedef enum
{
    l2_up_all_go = 1,
    l2_up_front_back,
    l2_up_behind_back,

    l2_down_behind_go = 4,
    l2_down_front_go,
    l2_down_all_back,
}L2_Leg_up_e;

typedef struct DJI_Board DJI_Board;

typedef struct
{
    float vx;
    float vy;
    float vw;
}chassis_speed_t;

typedef struct
{
    float x;
    float y;
    float z;
}chassis_pos_t;

typedef struct 
{
    chassis_speed_t current_speed;
    chassis_speed_t target_speed;
    chassis_pos_t pos;
    float target_yaw;
    float current_yaw;
    uint8_t chassis_emmergency_stop; /* 底盘急停状态 */
    float leg_wheel_speed; //腿轮子速度
}chassis_ctrl_t;

void chassis_init();
float Angle_Error(float target, float current);
void M2006_wheel_ctrl(float speed);
void joy_to_mps(chassis_ctrl_t *ctrl, const remote_t *input);
void key_to_chassis(chassis_ctrl_t *ctrl, const remote_t *input);
void M2006_wheel_ctrl(float speed);
void set_target_position(float posa,float front, float behind);
void leg_task(chassis_speed_t *chassis_speed,float *leg_wheel_speed);
float T_Speed_Control(float current, float target, float step);
uint8_t is_leg_out();
extern pid_t yaw_pid;
extern pid_t M2006_pid;
extern pid_t dt35_pid;
extern uint8_t l2_up_flag;
extern uint8_t l2_down_flag;
#endif
