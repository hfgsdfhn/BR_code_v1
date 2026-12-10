#include "xp_djboard.h"
#include "../Mechanism/Upper/upper.h"
#include "../Task/cup_task.h"
#include "fdcan.h"
#include <math.h>
#include <string.h>
#define XP_DJ_CMD_ID 0x300U
#define XP_DJ_FB_BASE 0x311U
#define XP_DJ_STATUS_BASE 0x321U
#define XP_DJ_ID_RANGE 0x10U
void XpDjBoard_SendTargets(uint8_t enable)
{
    can_frame_t f = {0};
    /* The small board zeroes itself alone: stay off the bus until it reports zero done,
       then forward the current mode and target (5 degrees first) and never substitute STOP. */
    (void)enable;
    if (!m2006_ucup[0].startup_zero_complete)
        return;
    f.hfdcan = &hfdcan3;
    f.id_type = FDCAN_STANDARD_ID;
    f.id = XP_DJ_CMD_ID;
    f.length = 8U;
    for (uint8_t i = 0U; i < 1U; i++)
    {
        float target_deg = m2006_ucup[i].target;
        int16_t target_raw = (int16_t)fmaxf(-32767.0f, fminf(32767.0f, target_deg * 10.0f));
        f.data[i * 4U] = (uint8_t)target_raw;
        f.data[i * 4U + 1U] = (uint8_t)((uint16_t)target_raw >> 8U);
        f.data[i * 4U + 2U] = (uint8_t)m2006_ucup[i].mode;
    }
    (void)BspCan_Send(&f);
}
static bool XpDjBoard_OnFeedbackFrame(const can_frame_t *f)
{
    uint8_t i = (uint8_t)(f->id - XP_DJ_FB_BASE);
    if (i >= (uint8_t)(sizeof(m2006_ucup) / sizeof(m2006_ucup[0])))
        return false;
    m2006_t *m = &m2006_ucup[i];
    /* The board sends a 16-bit wrapped encoder; accumulate it here like the working build. */
    uint16_t wrapped_encoder = (uint16_t)(((uint16_t)f->data[0] << 8) | f->data[1]);
    int32_t delta = (int32_t)wrapped_encoder - (int32_t)m->last_encoder;
    if (!m->received)
    {
        m->last_encoder = wrapped_encoder;
        delta = 0;
        m->received = true;
    }
    if (delta > 4096)
        delta -= 8192;
    else if (delta < -4096)
        delta += 8192;
    m->total_encoder += delta;
    m->last_encoder = wrapped_encoder;
    m->encoder = wrapped_encoder;
    m->speed_rpm = (int16_t)(((uint16_t)f->data[2] << 8) | f->data[3]);
    m->current_raw = (int16_t)(((uint16_t)f->data[4] << 8) | f->data[5]);
    m->temperature_c = f->data[6];
    m->position_rad = (float)m->total_encoder * TWO_PI /
                      (M2006_ENCODER_COUNT * M2006_REDUCTION_RATIO) * m->direction;
    m->received = true;
    m->feedback_age_cycles = 0U;
    suction_feedback_angle[ucup][i] = m->position_rad * ARM_RAD_TO_DEG;
    return true;
}
static bool XpDjBoard_OnStatusFrame(const can_frame_t *f)
{
    uint8_t i = (uint8_t)(f->id - XP_DJ_STATUS_BASE);
    if (i >= (uint8_t)(sizeof(m2006_ucup) / sizeof(m2006_ucup[0])))
        return false;
    m2006_t *m = &m2006_ucup[i];
    bool was_zero_complete = m->startup_zero_complete;
    m->startup_zero_complete = (f->data[0] & 1U) != 0U;
    m->feedback_online = (f->data[0] & 2U) != 0U;
    m->trajectory_active = (f->data[0] & 4U) != 0U;
    m->trajectory_pending = (f->data[0] & 8U) != 0U;
    m->startup_zero_calibrating = (f->data[0] & 16U) != 0U;
    if (!was_zero_complete && m->startup_zero_complete)
    {
        /* The board has just re-zeroed its encoder: re-anchor from the wrapped value
           carried by the last feedback frame instead of keeping the old offset. */
        int32_t anchored = (int32_t)m->encoder;
        if (anchored > 4096)
            anchored -= 8192;
        m->total_encoder = anchored;
        m->last_encoder = m->encoder;
        m->position_rad = (float)m->total_encoder * TWO_PI /
                          (M2006_ENCODER_COUNT * M2006_REDUCTION_RATIO) * m->direction;
        suction_feedback_angle[ucup][i] = m->position_rad * ARM_RAD_TO_DEG;
    }
    return true;
}
bool XpDjBoard_OnFrame(const can_frame_t *f)
{
    if (!f || f->hfdcan != &hfdcan3 || f->id_type != FDCAN_STANDARD_ID || f->length != 8U)
        return false;
    if (f->id >= XP_DJ_FB_BASE && f->id < (uint32_t)(XP_DJ_FB_BASE + XP_DJ_ID_RANGE))
        return XpDjBoard_OnFeedbackFrame(f);
    if (f->id >= XP_DJ_STATUS_BASE && f->id < (uint32_t)(XP_DJ_STATUS_BASE + XP_DJ_ID_RANGE))
        return XpDjBoard_OnStatusFrame(f);
    return false;
}
