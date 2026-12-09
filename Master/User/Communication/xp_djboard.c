#include "xp_djboard.h"
#include "../Mechanism/Upper/upper.h"
#include "../Task/cup_task.h"
#include "fdcan.h"
#include <math.h>
#include <string.h>
#define XP_DJ_CMD_ID 0x300U
#define XP_DJ_FB_BASE 0x311U
void XpDjBoard_SendTargets(uint8_t enable)
{
    can_frame_t f = {0};
    f.hfdcan = &hfdcan3;
    f.id_type = FDCAN_STANDARD_ID;
    f.id = XP_DJ_CMD_ID;
    f.length = 8U;
    for (uint8_t i = 0; i < 1; i++)
    {
        int16_t t = (int16_t)fmaxf(
            -3276.7f, fminf(3276.7f, m2006_ucup[i].target * 10.0f));
        f.data[i * 4] = (uint8_t)t;
        f.data[i * 4 + 1] = (uint8_t)((uint16_t)t >> 8);
        f.data[i * 4 + 2] =
            (enable && m2006_ucup[i].feedback_online && m2006_ucup[i].startup_zero_complete) ? M2006_MODE_POSITION : M2006_MODE_STOP;
    }
    (void)BspCan_Send(&f);
}
bool XpDjBoard_OnFrame(const can_frame_t *f)
{
    if (!f || f->hfdcan != &hfdcan3 || f->id_type != FDCAN_STANDARD_ID ||
        (f->id < XP_DJ_FB_BASE || f->id > XP_DJ_FB_BASE + 1U) || f->length != 8U)
        return false;
    uint8_t i = (uint8_t)(f->id - XP_DJ_FB_BASE);
    m2006_t *m = &m2006_ucup[i];
    uint16_t e = (uint16_t)(((uint16_t)f->data[0] << 8) | f->data[1]);
    int32_t d = (int32_t)e - m->last_encoder;
    if (d > 4096)
        d -= 8192;
    else if (d < -4096)
        d += 8192;
    if (!m->received)
    {
        m->last_encoder = e;
        d = 0;
        m->received = true;
    }
    m->total_encoder += d;
    m->last_encoder = e;
    m->encoder = e;
    m->speed_rpm = (int16_t)(((uint16_t)f->data[2] << 8) | f->data[3]);
    m->current_raw = (int16_t)(((uint16_t)f->data[4] << 8) | f->data[5]);
    m->temperature_c = f->data[6];
    m->position_rad = (float)m->total_encoder * TWO_PI /
                      (M2006_ENCODER_COUNT * M2006_REDUCTION_RATIO) * m->direction;
    bool was_zero_complete = m->startup_zero_complete;
    m->startup_zero_complete = (f->data[7] & 1U) != 0U;
    if (!was_zero_complete && m->startup_zero_complete)
    {
        /* The board has already re-zeroed its encoder before sending this frame.
         * Keep the position contained in this frame instead of discarding it.
         */
        m->total_encoder = (e > 4096U) ? ((int32_t)e - 8192) : (int32_t)e;
        m->last_encoder = e;
        m->position_rad = (float)m->total_encoder * TWO_PI /
                          (M2006_ENCODER_COUNT * M2006_REDUCTION_RATIO) * m->direction;
        M2006_SetTargetDeferred(m, M2006_MODE_POSITION, M2006_STARTUP_HOLD_DEG);
    }
    m->feedback_online = (f->data[7] & 2U) != 0U;
    m->trajectory_active = (f->data[7] & 4U) != 0U;
    m->trajectory_pending = (f->data[7] & 8U) != 0U;
    m->startup_zero_calibrating = (f->data[7] & 16U) != 0U;
    m->feedback_age_cycles = 0U;
    suction_feedback_angle[ucup][i] = m->position_rad * ARM_RAD_TO_DEG;
    return true;
}






