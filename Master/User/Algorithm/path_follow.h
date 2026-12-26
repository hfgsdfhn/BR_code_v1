
#ifndef PATH_FOLLOW_H
#define PATH_FOLLOW_H

#include <stdbool.h>
#include "chassis.h"
#include <stdint.h>

#define br_path_count 26

typedef struct
{
    float x;
    float y;
    float theta;
    float yaw;
    float s;
    float velocity;
} path_point_t;

typedef struct
{
    const void *path;
    uint16_t path_size;
    uint16_t nearest_index;
    float lookahead_m;
    float normal_gain;
    float normal_speed_limit;
    float yaw_gain;
    float yaw_speed_limit;
    float finish_distance_m;
    pid_t endpoint_x_pid;
    pid_t endpoint_y_pid;
    bool finished;
    float start_yaw;
    uint8_t start_yaw_ok;
} path_follow_t;

typedef enum
{
    GO_TO_SLOPE = 0,
    TO_NEAR_L1_PUBLIC_BIG_BLOCK,
    TO_NEAR_L1_PRIVATE_BIG_BLOCK,
    TO_NEAR_L1_PRIVATE_SKY_BLOCK,
    TO_NEAR_L1_PUBLIC_SKY_BLOCK,
    BACK_TO_HANDOFF_THEN_BALL_PICKUP,
    BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF,
    BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF,
    TO_FIVE_COLOR_STONE_L2_PREP_POINT,
    TO_FIVE_COLOR_STONE_PLACE,
    DUI_KUAI_DADI,
    SHANG_L2,
    DUI_KUAI_OK,
    GO_L2_NEAR,
    GO_L2_FAR,
    BACK_L2_NEAR,
    BACK_L2_FAR,
    DOWN_L2,
    L2_N_Tian,
    L2_F_Tian,
    TO_L2_Tian,
    QIU_BACK,
    L2_OPP_R,
    L2_OPP_L,
    L2_OPP_R_BACK,
    L2_OPP_L_BACK,
    PATH_STATE_NO,
}path_name_e;

bool PathFollow_Init(path_follow_t *follow,     // 路径跟踪结构体
                     const void *path,          // 路径点数组
                     uint16_t path_size,        // 路径点数量
                     float lookahead_m,        // 前视距离（m）
                     float normal_gain,         // 法向 P 增益
                     float normal_speed_limit,  // 法向速度限制（m/s）
                     float finish_distance_m);  // 结束距离（m）

void PathFollow_Reset(path_follow_t *follow);

bool PathFollow_Calc(path_follow_t *follow,
                     float x_m,
                     float y_m,
                     chassis_speed_t *speed);

float PathFollow_GetYaw(const path_follow_t *follow);   //获取机器人位置的yaw
float PathFollow_GetTargetYaw(path_follow_t *follow,
                              float target_yaw,
                              float start_yaw,
                              uint8_t begin_point,
                              uint8_t end_point);
float PathFollow_WrapPi(float angle);
extern path_follow_t br_path[br_path_count];
extern path_name_e path_name;

#endif
