
#include "path_follow.h"
#include "mins_imu.h"
#include "chassis.h"
#include <math.h>
#include "stddef.h"

path_follow_t br_path[br_path_count];
/* 上电默认无自动路径：自动模式下未下发路径时底盘由摇杆控制，
   只有 path_name 被赋值为具体路径后才由 auto_path() 接管。 */
path_name_e path_name = PATH_STATE_NO;
pid_t path_yaw = {
    .kp = 5,
    .output_limit = 6,
};
int path_index;

static float PathFollow_Abs(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float PathFollow_Clamp(float value, float limit)
{
    limit = PathFollow_Abs(limit);
    if (value > limit)
    {
        return limit;
    }
    if (value < -limit)
    {
        return -limit;
    }
    return value;
}

float PathFollow_WrapPi(float angle)
{
    while (angle >= 3.1415926f)
    {
        angle -= 6.2831852f;
    }
    while (angle < -3.1415926f)
    {
        angle += 6.2831852f;
    }
    return angle;
}

static bool PathFollow_Distance_Check(float x_m,
                                      float y_m,
                                      const path_point_t *nearest)
{
    float dx;
    float dy;

    if (nearest == NULL)
    {
        return false;
    }

    dx = x_m - nearest->x;
    dy = y_m - nearest->y;

    if ((dx * dx + dy * dy) > 1.0f)
    {
        return false;
    }

    return true;
}

bool PathFollow_Init(path_follow_t *follow,     // 路径跟踪结构体
                     const void *path,          // 路径点数组
                     uint16_t path_size,        // 路径点数量
                     float lookahead_m,        // 前视距离（m）
                     float normal_gain,         // 法向 P 增益
                     float normal_speed_limit,  // 法向速度限制（m/s）
                     float finish_distance_m)  // 结束距离（m）
{
    if ((follow == 0) || (path == 0) || (path_size == 0U) ||
        (lookahead_m < 0.0f) || (normal_gain < 0.0f) ||
        (normal_speed_limit < 0.0f) ||
        (finish_distance_m < 0.0f))
    {
        return false;
    }

    follow->path = path;
    follow->path_size = path_size;
    follow->lookahead_m = lookahead_m;
    follow->normal_gain = normal_gain;
    follow->normal_speed_limit = normal_speed_limit;
    follow->finish_distance_m = finish_distance_m;
    if (!PID_Init(&follow->endpoint_x_pid, normal_gain, 0.0f, 0.0f,
                  normal_speed_limit, 0.0f) ||
        !PID_Init(&follow->endpoint_y_pid, normal_gain, 0.0f, 0.0f,
                  normal_speed_limit, 0.0f))
    {
        return false;
    }

    PathFollow_Reset(follow);

    return true;
}


void PathFollow_Reset(path_follow_t *follow)
{
    if (follow != 0)
    {
        follow->nearest_index = 0U;
        follow->finished = false;
        follow->start_yaw = 0.0f;
        follow->start_yaw_ok = 0U;
        PID_Reset(&follow->endpoint_x_pid);
        PID_Reset(&follow->endpoint_y_pid);
    }
}



bool PathFollow_Calc(path_follow_t *follow,
                     float x_m,
                     float y_m,
                     chassis_speed_t *speed)
{
    const path_point_t *points;
    const path_point_t *nearest;
    const path_point_t *target;

    uint16_t index;
    uint16_t target_index;

    float nearest_distance;
    float distance;
    float target_s;

    float dx;
    float dy;

    float tangent_x;
    float tangent_y;
    float normal_x;
    float normal_y;

    float normal_error;
    float normal_speed;
    float tangent_speed;

    if (speed == NULL)
    {
        return false;
    }

    speed->vx = 0.0f;
    speed->vy = 0.0f;


    if ((follow == NULL) ||
        (follow->path == NULL) ||
        (follow->path_size == 0U))
    {
        return false;
    }

    if (follow->finished)
    {
        return true;
    }

    points = (const path_point_t *)follow->path;

    if (follow->nearest_index >= follow->path_size)
    {
        follow->nearest_index = 0U;
    }

    nearest = &points[follow->nearest_index];
    nearest_distance = 1.0e30f;

    /* 搜索距离机器人最近的路径点 */
    for (index = follow->nearest_index;
         index < follow->path_size;
         index++)
    {
        dx = x_m - points[index].x;
        dy = y_m - points[index].y;

        distance = dx * dx + dy * dy;

        if (distance < nearest_distance)
        {
            nearest_distance = distance;
            follow->nearest_index = index;
            nearest = &points[index];
        }
    }

    /* 计算前视目标路径长度 */
    target_s = nearest->s + follow->lookahead_m;

    if (target_s > points[follow->path_size - 1U].s)
    {
        target_s = points[follow->path_size - 1U].s;
    }

    /* 根据前视距离寻找目标点 */
    target_index = follow->nearest_index;

    while ((target_index + 1U < follow->path_size) &&
           (points[target_index + 1U].s < target_s))
    {
        target_index++;
    }

    target = &points[target_index];

    /* 判断是否到达路径终点 */
    dx = x_m - points[follow->path_size - 1U].x;
    dy = y_m - points[follow->path_size - 1U].y;

    distance = dx * dx + dy * dy;

    if (distance <= follow->finish_distance_m *
                    follow->finish_distance_m)
    {
        follow->finished = true;
        return true;
    }
    else if (follow->nearest_index == (follow->path_size - 1U))
    {
        speed->vx = PathFollow_Clamp(
            PID_Calc(&follow->endpoint_x_pid,
                     points[follow->path_size - 1U].x, x_m, 0.002f),
            follow->normal_speed_limit);
        speed->vy = -PathFollow_Clamp(
            PID_Calc(&follow->endpoint_y_pid,
                     points[follow->path_size - 1U].y, y_m, 0.002f),
            follow->normal_speed_limit);
        return true;
    }
    /* 距离保护 */
    if (!PathFollow_Distance_Check(x_m, y_m, nearest))
    {
        return false;
    }
    /* 计算路径切线方向 */
    tangent_x = cosf(target->theta);
    tangent_y = -sinf(target->theta);

    /* 计算路径法线方向 */
    normal_x = sinf(nearest->theta);
    normal_y = cosf(nearest->theta);

    /* 计算机器人相对于最近路径点的法向误差 */
    dx = x_m - nearest->x;
    dy = y_m - nearest->y;

    normal_error = dx * normal_x + dy * normal_y;

    /* 法向纠偏速度 */
    normal_speed = -PathFollow_Clamp(
        follow->normal_gain * normal_error,
        follow->normal_speed_limit);

    /* 路径切线前进速度 */
    tangent_speed = target->velocity;

    /* 合成底盘速度 */
    speed->vx = tangent_speed * tangent_x +
                normal_speed * normal_x;

    speed->vy = -(tangent_speed * tangent_y +
                normal_speed * normal_y);

    return true;
}

float PathFollow_GetYaw(const path_follow_t *follow)
{
    if ((follow == NULL) ||
        (follow->path == NULL) ||
        (follow->path_size == 0U) ||
        (follow->nearest_index >= follow->path_size))
    {
        return 0.0f;
    }

    return ((const path_point_t *)follow->path)
           [follow->nearest_index].yaw;
}

float PathFollow_GetTargetYaw(path_follow_t *follow,
                              float target_yaw,
                              float start_yaw,
                              uint8_t begin_point,
                              uint8_t end_point)
{
    float yaw_delta;

    if ((follow == NULL) ||
        (follow->path == NULL) ||
        (follow->path_size == 0U) ||
        (begin_point >= end_point) ||
        (end_point > follow->path_size) ||
        (follow->nearest_index >= follow->path_size))
    {
        return PathFollow_WrapPi(start_yaw);
    }
    if(!follow->start_yaw_ok)
    {
        follow->start_yaw = start_yaw;
        follow->start_yaw_ok = 1;
    }
    yaw_delta = PathFollow_WrapPi(target_yaw - follow->start_yaw);

    if (follow->nearest_index <= begin_point)
    {
        return PathFollow_WrapPi(start_yaw);
    }
    if (follow->nearest_index >= end_point)
    {
        return target_yaw;
    }

    return PathFollow_WrapPi(
        follow->start_yaw + yaw_delta *
        ((float)(follow->nearest_index - begin_point) /
         (float)(end_point - begin_point)));
}
