#include "m2006_simple.h"
#include <math.h>
#include <string.h>
static int16_t motor_commands[4];
static int16_t read_s16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8U) | p[1]);
}
static uint16_t read_u16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8U) | p[1]);
}
HAL_StatusTypeDef M2006_SimpleInit(m2006_simple_t *m, CAN_HandleTypeDef *motor_can,
                                   CAN_HandleTypeDef *host_can, uint8_t id, int direction)
{
    if (!m || !motor_can || !host_can || id < 1U || id > 2U)
        return HAL_ERROR;
    memset(m, 0, sizeof(*m));
    m->motor_can = motor_can;
    m->host_can = host_can;
    m->id = id;
    m->direction = direction < 0 ? -1 : 1;
    m->mode = M2006_SIMPLE_MODE_STOP;
    return HAL_OK;
}
void M2006_SimpleSetTarget(m2006_simple_t *m, uint8_t mode, float target)
{
    if (m)
    {
        m->mode = mode;
        m->target_deg = target;
    }
}
void M2006_SimpleSetEnable(m2006_simple_t *m, uint8_t enable)
{
    if (m && !enable)
        m->mode = M2006_SIMPLE_MODE_STOP;
}
void M2006_SimpleOnMotorFrame(m2006_simple_t *m, const can_frame_t *f)
{
    int32_t d;
    if (!m || !f || f->hcan != m->motor_can || f->id_type != CAN_ID_STD ||
        f->id != (0x200U + m->id) || f->length != 8U)
        return;
    m->encoder = read_u16(f->data);
    m->speed_rpm = read_s16(f->data + 2);
    m->current_raw = read_s16(f->data + 4);
    m->temperature = f->data[6];
    if (!m->received)
    {
        m->last_encoder = m->encoder;
        m->received = true;
        d = 0;
    }
    else
    {
        d = (int32_t)m->encoder - m->last_encoder;
        if (d > 4096)
            d -= 8192;
        else if (d < -4096)
            d += 8192;
    }
    m->total_encoder += d;
    m->last_encoder = m->encoder;
    m->feedback_online = true;
}
void M2006_SimpleService(m2006_simple_t *m, float dt)
{
    can_frame_t f;
    float pos_deg;
    if (!m)
        return;
    pos_deg = (float)m->total_encoder * 360.0f / (8192.0f * 36.0f);
    if (m->mode == M2006_SIMPLE_MODE_POSITION && m->feedback_online)
    {
        float err = (m->target_deg - pos_deg) * (float)m->direction;
        float cmd = err * 120.0f - (float)m->speed_rpm * 0.02f;
        if (cmd > 8000)
            cmd = 8000;
        if (cmd < -8000)
            cmd = -8000;
        m->command_current = (int16_t)cmd;
    }
    else
        m->command_current = 0;
    motor_commands[m->id - 1U] = m->command_current;
    memset(&f, 0, sizeof(f));
    f.hcan = m->motor_can;
    f.id_type = CAN_ID_STD;
    f.id = 0x200U;
    f.length = 8U;
    for (uint8_t i = 0; i < 4; i++)
    {
        f.data[2 * i] = (uint8_t)(motor_commands[i] >> 8);
        f.data[2 * i + 1] = (uint8_t)motor_commands[i];
    }
    (void)BspCan_Send(&f);
    (void)dt;
}
void M2006_SimpleSendHostFeedback(const m2006_simple_t *m)
{
    can_frame_t f;
    if (!m || !m->received)
        return;
    memset(&f, 0, sizeof(f));
    f.hcan = m->host_can;
    f.id_type = CAN_ID_STD;
    f.id = M2006_SIMPLE_FB_BASE + (m->id - 1U);
    f.length = 8U;
    f.data[0] = (uint8_t)(m->encoder >> 8);
    f.data[1] = (uint8_t)m->encoder;
    f.data[2] = (uint8_t)(m->speed_rpm >> 8);
    f.data[3] = (uint8_t)m->speed_rpm;
    f.data[4] = (uint8_t)(m->current_raw >> 8);
    f.data[5] = (uint8_t)m->current_raw;
    f.data[6] = m->temperature;
    f.data[7] = m->feedback_online ? 1U : 0U;
    (void)BspCan_Send(&f);
}
