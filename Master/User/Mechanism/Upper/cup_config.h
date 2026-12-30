#ifndef BR_CUP_CONFIG_H
#define BR_CUP_CONFIG_H
#include <stdint.h>

#define BR_M2006_UPPER_CUP_ID2_MAX_DEG 620.0f /* M2006 上层杯 ID2 最大角度限制 */
#define BR_M2006_LOWER_CUP_ID2_MAX_DEG 900.0f /* M2006 下层杯 ID2 最大角度限制 */

#define BR_M2006_UPPER_CUP_STP23L_MAX_DEG 610.0f /* M2006_UPPER_CUP_STP23L 最大角度限制 */
#define BR_M2006_LOWER_CUP_STP23L_MAX_DEG 900.0f /* M2006_LOWER_CUP_STP23L 最大角度限制 */

typedef struct
{
    float m2006_cup0_position_kp;
    float m2006_cup0_position_ki;
    float m2006_cup0_position_kd;
    float m2006_cup0_speed_kp;
    float m2006_cup0_speed_ki;
    float m2006_cup0_speed_kd;
    float m2006_cup1_position_kp;
    float m2006_cup1_position_ki;
    float m2006_cup1_position_kd;
    float m2006_cup1_speed_kp;
    float m2006_cup1_speed_ki;
    float m2006_cup1_speed_kd;
    float j4310_ucup_mit_kp;
    float j4310_ucup_mit_kd;
    float el05_ucup_mit_kp;
    float el05_ucup_mit_kd;
} cup_pid_t;

typedef struct
{
    float m2006_cup0_time_s;
    float m2006_cup1_time_s;
    float m2006_cup1_rotation_time_s;
    float el05_ucup_time_s;
    float el05_ucup_rotation_time_s;
    float el05_ucup_max_accel_rad_s2;
    float j4310_ucup_time_s;
    float aux_m3508_time_s;
    float m2006_speed_ramp_accel_rad_s2;
    float m2006_cup0_max_speed_rad_s;
    float m2006_cup0_max_accel_rad_s2;
    float m2006_cup1_max_speed_rad_s;
    float m2006_cup1_max_accel_rad_s2;
    uint8_t m2006_cup0_use_quintic;
    uint8_t m2006_cup1_use_quintic;
} cup_trajectory_t;

/* 仅在机械臂控制模块中分配存储，所有任务共享同一份参数。 */
#ifdef UPPER_CONFIG_IMPLEMENTATION
volatile cup_pid_t cup_pid =
{
    /* 上下杯零号轴共用的位置环和速度环增益。 */
    .m2006_cup0_position_kp = 70.247779608f,
    .m2006_cup0_position_ki = 100.359877560f,
    .m2006_cup0_position_kd = 0.0f,
    .m2006_cup0_speed_kp = 2.0f,
    .m2006_cup0_speed_ki = 10.0f,
    .m2006_cup0_speed_kd = 0.0f,

    /* 下杯一号轴的位置环和速度环增益。 */
    .m2006_cup1_position_kp = 80.247779608f,
    .m2006_cup1_position_ki = 50.359877560f,
    .m2006_cup1_position_kd = 0.0f,
    .m2006_cup1_speed_kp = 2.0f,
    .m2006_cup1_speed_ki = 5.0f,
    .m2006_cup1_speed_kd = 0.0f,

    /* 上杯两台电机的位置与速度增益。 */
    .j4310_ucup_mit_kp = 200.0f,
    .j4310_ucup_mit_kd = 1.0f,
    .el05_ucup_mit_kp = 200.0f,
    .el05_ucup_mit_kd = 1.0f,
};

volatile cup_trajectory_t cup_trajectory =
{
    /* 五次轨迹时间以秒为单位。开关为 1 时启用，轴零由上下杯共用。 */
    .m2006_cup0_time_s = 0.0f,
    .m2006_cup0_use_quintic = 0U,
    .m2006_cup1_time_s = 0.8f,
    .m2006_cup1_rotation_time_s = 1.2f,
    .m2006_cup1_use_quintic = 1U,

    /* 上杯旋转与普通动作分别计时，最大加速度单位为弧度每二次方秒。 */
    .el05_ucup_time_s = 0.8f,
    .el05_ucup_rotation_time_s = 1.2f,
    .el05_ucup_max_accel_rad_s2 = 45.0f,
    .j4310_ucup_time_s = 1.0f,

    /* 下杯辅助电机轨迹时间，单位为秒。 */
    .aux_m3508_time_s = 0.7f,

    /* 速度单位为弧度每秒，加速度单位为弧度每二次方秒。 */
    .m2006_speed_ramp_accel_rad_s2 = 20.0f,
    .m2006_cup0_max_speed_rad_s = 20.35987756f,
    .m2006_cup0_max_accel_rad_s2 = 20.0f,
    .m2006_cup1_max_speed_rad_s = 52.35987756f,
    .m2006_cup1_max_accel_rad_s2 = 50.0f,
};
#else
extern volatile cup_pid_t cup_pid;
extern volatile cup_trajectory_t cup_trajectory;
#endif

#endif
