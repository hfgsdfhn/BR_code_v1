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
/* The board stamps its frames so that a mixed pair of firmwares cannot silently
   feed a wrong angle to the master. */
#define XP_DJ_FB_LAYOUT_MAGIC 0xA5U
#define XP_DJ_PROTOCOL_VERSION 0x02U
/* 诊断计数：在 Keil 里看这几个变量就能判断上吸盘链路断在哪一段。 */
volatile uint32_t xp_dj_send_count;
volatile uint32_t xp_dj_send_hold;
volatile uint32_t xp_dj_send_fail;
volatile uint32_t xp_dj_fb_frames;
volatile uint32_t xp_dj_status_frames;
volatile uint32_t xp_dj_bad_magic;
volatile uint32_t xp_dj_bad_version;
volatile uint8_t xp_dj_last_mode;
volatile int16_t xp_dj_last_target_raw;
#define XP_DJ_MODE_POSITION 3U
#define XP_DJ_COMMAND_PERIOD_MS 2U

void XpDjBoard_SendTargets(uint8_t enable)
{
    static uint32_t last_send_tick;
    uint32_t now = HAL_GetTick();

    if (last_send_tick != 0U && (uint32_t)(now - last_send_tick) < XP_DJ_COMMAND_PERIOD_MS)
        return;
    last_send_tick = now;

    can_frame_t f = {0};
    /* 小板自己回零。主控没收到状态帧时不能再整帧丢弃：一次丢帧就会把上吸盘永久锁死。
       未确认回零前发 5 度位置保护位，确认后再转发真实模式与目标。 */
    bool zero_ready = m2006_ucup[0].startup_zero_complete;
    f.hfdcan = &hfdcan3;
    f.id_type = FDCAN_STANDARD_ID;
    f.id = XP_DJ_CMD_ID;
    f.length = 8U;
    for (uint8_t i = 0U; i < 1U; i++)
    {
        float target = zero_ready ? m2006_ucup[i].target : 5.0f;
        uint8_t mode = zero_ready ? (uint8_t)m2006_ucup[i].mode : (uint8_t)XP_DJ_MODE_POSITION;
        if (enable == 0U)
        {
            /* 总使能关闭：小板收 mode=0(STOP)、目标 0，上吸盘 M2006 失能。 */
            target = 0.0f;
            mode = 0U;
        }
        int16_t target_raw = (int16_t)fmaxf(-32767.0f, fminf(32767.0f, target * 10.0f));
        f.data[i * 4U] = (uint8_t)target_raw;
        f.data[i * 4U + 1U] = (uint8_t)((uint16_t)target_raw >> 8U);
        f.data[i * 4U + 2U] = mode;
        xp_dj_last_mode = mode;
        xp_dj_last_target_raw = target_raw;
    }
    if (BspCan_Send(&f))
    {
        xp_dj_send_count++;
        if (!zero_ready)
            xp_dj_send_hold++;
    }
    else
    {
        xp_dj_send_fail++;
    }
}
static bool XpDjBoard_OnFeedbackFrame(const can_frame_t *f)
{
    uint8_t i = (uint8_t)(f->id - XP_DJ_FB_BASE);
    m2006_t *m;
    int32_t counts;

    if (i >= (uint8_t)(sizeof(m2006_ucup) / sizeof(m2006_ucup[0])))
        return false;
    /* A board still flashed with the 16-bit wrapped encoder must never be decoded
       here: its bytes would look alive while every angle reads garbage. */
    if (f->data[7] != XP_DJ_FB_LAYOUT_MAGIC)
        xp_dj_bad_magic++;
    else
        xp_dj_fb_frames++;
    m = &m2006_ucup[i];
    /* The board sends the zero-relative count itself. Accumulating 16-bit deltas and
       re-anchoring them on the zero flag only recovers the angle modulo 10 output
       degrees, which breaks as soon as the master reboots after the board has homed. */
    counts = (int32_t)(((uint32_t)f->data[0] << 24) | ((uint32_t)f->data[1] << 16) |
                       ((uint32_t)f->data[2] << 8) | (uint32_t)f->data[3]);
    m->total_encoder = counts;
    m->encoder = (uint16_t)(((counts % 8192) + 8192) % 8192);
    m->last_encoder = m->encoder;
    m->speed_rpm = (int16_t)(((uint16_t)f->data[4] << 8) | f->data[5]);
    m->temperature_c = f->data[6];
    m->position_rad = (float)counts * TWO_PI /
                      (M2006_ENCODER_COUNT * M2006_REDUCTION_RATIO) * m->direction;
    m->received = true;
    m->feedback_age_cycles = 0U;
    suction_feedback_angle[ucup][i] = m->position_rad * ARM_RAD_TO_DEG;
    return true;
}
static bool XpDjBoard_OnStatusFrame(const can_frame_t *f)
{
    uint8_t i = (uint8_t)(f->id - XP_DJ_STATUS_BASE);
    m2006_t *m;

    if (i >= (uint8_t)(sizeof(m2006_ucup) / sizeof(m2006_ucup[0])))
        return false;
    if (f->data[4] != XP_DJ_PROTOCOL_VERSION)
        xp_dj_bad_version++;
    else
        xp_dj_status_frames++;
    m = &m2006_ucup[i];
    /* The position is already absolute, so a freshly reported zero needs no re-anchor. */
    m->startup_zero_complete = (f->data[0] & 1U) != 0U;
    m->feedback_online = (f->data[0] & 2U) != 0U;
    m->trajectory_active = (f->data[0] & 4U) != 0U;
    m->trajectory_pending = (f->data[0] & 8U) != 0U;
    m->startup_zero_calibrating = (f->data[0] & 16U) != 0U;
    m->current_raw = (int16_t)(((uint16_t)f->data[1] << 8) | f->data[2]);
    m->temperature_c = f->data[3];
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
