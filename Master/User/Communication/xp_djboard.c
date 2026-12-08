#include "xp_djboard.h"
#include "../Mechanism/Upper/upper.h"
#include "../Task/cup_task.h"
#include "fdcan.h"
#include "../Task/my_main.h"
#include "../Driver/Motor/DM_J4310/j4310.h"
#include <math.h>
#include <string.h>
#define XP_DJ_CMD_ID 0x300U
#define XP_DJ_FB_BASE 0x311U
#define XP_DJ_J4310_CMD_ID 0x302U
#define XP_DJ_J4310_FB_ID 0x313U
void XpDjBoard_SendTargets(uint8_t enable)
{
    can_frame_t f = {0};
    f.hfdcan = &hfdcan3;
    f.id_type = FDCAN_STANDARD_ID;
    f.id = XP_DJ_CMD_ID;
    f.length = 8U;
    for (uint8_t i = 0U; i < 2U; i++)
    {
        float target_deg = enable ? m2006_ucup[i].target : 0.0f;
        int16_t target_raw = (int16_t)fmaxf(-32767.0f, fminf(32767.0f, target_deg * 10.0f));
        f.data[i * 4U] = (uint8_t)target_raw;
        f.data[i * 4U + 1U] = (uint8_t)((uint16_t)target_raw >> 8U);
        f.data[i * 4U + 2U] = enable ? (uint8_t)m2006_ucup[i].mode : M2006_MODE_STOP;
    }
    (void)BspCan_Send(&f);
    XpDjBoard_SendJ4310Target(enable);
}
void XpDjBoard_SendJ4310Target(uint8_t enable)
{
    can_frame_t f = {0};
    float target_deg = enable ? suction_target[ucup][2U] : 0.0f;
    int16_t target_raw = (int16_t)fmaxf(-32767.0f, fminf(32767.0f, target_deg * 10.0f));
    f.hfdcan = &hfdcan3; f.id_type = FDCAN_STANDARD_ID; f.id = XP_DJ_J4310_CMD_ID; f.length = 8U;
    f.data[0] = (uint8_t)target_raw; f.data[1] = (uint8_t)((uint16_t)target_raw >> 8U);
    f.data[2] = enable ? (uint8_t)J4310_MODE_POSITION : (uint8_t)J4310_MODE_STOP;
    (void)BspCan_Send(&f);
}
bool XpDjBoard_OnFrame(const can_frame_t *f)
{
    if (!f || f->hfdcan != &hfdcan3 || f->id_type != FDCAN_STANDARD_ID || f->length != 8U)
        return false;
    if (f->id == XP_DJ_J4310_FB_ID)
    {
        int16_t raw = (int16_t)(((uint16_t)f->data[0] << 8U) | f->data[1]);
        j4310_ucup.feedback.position_rad = (float)raw * 0.1f * J4310_DEG_TO_RAD;
        j4310_ucup.feedback.state = f->data[6]; j4310_ucup.feedback.received = true; j4310_ucup.feedback.age_cycles = 0U;
        suction_feedback_angle[ucup][2U] = (float)raw * 0.1f;
        return true;
    }
    if (f->id < XP_DJ_FB_BASE || f->id > XP_DJ_FB_BASE + 1U)
        return false;
    if (!f || f->hfdcan != &hfdcan3 || f->id_type != FDCAN_STANDARD_ID ||
        (f->id < XP_DJ_FB_BASE || f->id > XP_DJ_FB_BASE + 1U) || f->length != 8U)
        return false;
    uint8_t i = (uint8_t)(f->id - XP_DJ_FB_BASE);
    m2006_t *m = &m2006_ucup[i];
    uint32_t encoded_total = ((uint32_t)f->data[0] << 24) |
                            ((uint32_t)f->data[1] << 16) |
                            ((uint32_t)f->data[2] << 8) |
                            (uint32_t)f->data[3];
    int32_t total_encoder = (int32_t)encoded_total;
    m->total_encoder = total_encoder;
    m->encoder = (uint16_t)(total_encoder % 8192);
    m->last_encoder = m->encoder;
    m->speed_rpm = (int16_t)(((uint16_t)f->data[4] << 8) | f->data[5]);
    m->current_raw = (int16_t)(int8_t)f->data[6];
    m->position_rad = (float)m->total_encoder * TWO_PI /
                      (M2006_ENCODER_COUNT * M2006_REDUCTION_RATIO) * m->direction;
    m->received = true;
    m->feedback_age_cycles = 0U;
    m->startup_zero_complete = (f->data[7] & 1U) != 0U;
    m->feedback_online = (f->data[7] & 2U) != 0U;
    m->trajectory_active = (f->data[7] & 4U) != 0U;
    m->trajectory_pending = (f->data[7] & 8U) != 0U;
    m->startup_zero_calibrating = (f->data[7] & 16U) != 0U;
    m->feedback_age_cycles = 0U;
    suction_feedback_angle[ucup][i] = m->position_rad * ARM_RAD_TO_DEG;
    return true;
}






