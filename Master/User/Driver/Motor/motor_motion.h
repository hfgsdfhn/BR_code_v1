#ifndef MOTOR_MOTION_H
#define MOTOR_MOTION_H

#include "quintic_planner.h"
#include "trapezoid_planner.h"
#include <stdbool.h>
#include <math.h>

/* 将规划时长向上对齐到整控制周期，避免提前到达目标。 */
static inline uint32_t Motor_DurationMs(float duration_s, uint32_t period_ms)
{
    float ms = duration_s * 1000.0f;
    return ms > 0.0f ? (uint32_t)(ceilf(ms / period_ms) * period_ms) : 0U;
}

/* 调用方已判断轨迹处于运行中，时长大于零。 */
static inline void Motor_Sample(float start, float delta, float k0, float duration, float elapsed,
                                float *position, float *velocity, float *acceleration)
{
    quintic_plan_t plan;
    plan.start = start;
    plan.delta = delta;
    plan.k0 = k0;
    plan.duration = duration;
    plan.v_scale = delta / duration;
    Quintic_Sample(&plan, elapsed, position, velocity, acceleration);
}

/* 反馈中断后重新以实测速度起步，正常周期只限制单次积分时间。 */
static inline float Motor_PlanSpeed(trapezoid_t *planner, bool *valid, uint32_t *last_tick, uint32_t now,
                                    float speed, float target, float accel, float reseed_s, float max_dt_s)
{
    float dt = (now - *last_tick) * 0.001f;
    if (!*valid || dt > reseed_s)
    {
        Trapezoid_Reset(planner, speed);
        dt = 0.0f;
    }
    else if (dt > max_dt_s)
        dt = max_dt_s;
    *last_tick = now;
    *valid = true;
    planner->a_acc = accel;
    planner->a_dec = accel;
    return Trapezoid_Update(planner, target, dt);
}

#endif
