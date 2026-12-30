#ifndef MOTOR_MATH_H
#define MOTOR_MATH_H

#include <math.h>
#include <stdint.h>

static inline float Motor_Clamp(float value, float lo, float hi)
{
    return value < lo ? lo : (value > hi ? hi : value);
}

static inline uint16_t Motor_ReadBE16(const uint8_t *data)
{
    return ((uint16_t)data[0] << 8U) | data[1];
}

static inline float Motor_NormalizeAngle(float angle, float period)
{
    angle = fmodf(angle + 0.5f * period, period);
    if (angle < 0.0f)
        angle += period;
    return angle - 0.5f * period;
}

#endif
