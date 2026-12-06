#include "bsp_can.h"
#include "can.h"
#include "m2006.h"
#include "my_main.h"
#include <stdint.h>
#include <math.h>
#include <string.h>
#define XP_DJBOARD_CMD_ID 0x300U
#define XP_DJBOARD_FB_ID_BASE 0x311U
static void ConfigureMotor(m2006_t *motor, float max_angle_deg, float trajectory_time_s, float position_kp, float position_ki, float speed_kp, float speed_ki)
{
    motor->max_output_angle_deg = max_angle_deg;
    motor->trajectory_time_s = trajectory_time_s;
    motor->trajectory_enabled = trajectory_time_s > 0.0f;
    motor->position_pid.kp = position_kp;
    motor->position_pid.ki = position_ki;
    motor->position_pid.kd = 0.0f;
    motor->speed_pid.kp = speed_kp;
    motor->speed_pid.ki = speed_ki;
    motor->speed_pid.kd = 0.0f;
}

void XpDjBoard_H723_ApplyLocalConfig(m2006_t motors[2])
{
    if (!motors)
        return;
    ConfigureMotor(&motors[0], 890.0f, 0.0f, 80.247779608f, 200.359877560f, 2.0f, 10.0f);
    ConfigureMotor(&motors[1], 190.0f, 1.0f, 80.247779608f, 200.359877560f, 2.0f, 10.0f);
}
static int16_t ReadS16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}
void XpDjBoard_H723_OnHostFrame(const can_frame_t *frame, m2006_t motors[2])
{
    if (!frame || !motors || frame->hcan != &hcan1 || frame->id_type != CAN_ID_STD)
        return;
    if (frame->id != XP_DJBOARD_CMD_ID || frame->length < 8U)
        return;
    for (uint8_t i = 0U; i < 2U; i++)
    {
        int16_t raw = ReadS16(&frame->data[i * 4U]);
        float target = (float)raw / 10.0f;
        m2006_mode_t mode = (m2006_mode_t)frame->data[i * 4U + 2U];
        if (i == 1U)
        {
            float current = motors[i].position_rad / M2006_DEG_TO_RAD;
            motors[i].trajectory_time_s =
                (target > 100.0f || (target <= 10.0f && current > 100.0f)) ? 2.0f : 1.0f;
        }
        if (!motors[i].startup_zero_complete)
        {
            M2006_SetTargetDeferred(&motors[i], M2006_MODE_STOP, 0.0f);
            continue;
        }
        M2006_SetTargetDeferred(&motors[i], mode, target);
    }
    Board_CanHostFrameParsed();
}
void XpDjBoard_H723_SendFeedback(const m2006_t *motor)
{
    can_frame_t f = {0};
    if (!motor || !motor->received)
        return;
    f.hcan = &hcan1;
    f.id_type = CAN_ID_STD;
    f.id = XP_DJBOARD_FB_ID_BASE + (motor->id - 2U);
    f.length = 8U;
    /* Return the software-zeroed cumulative encoder so a master reset preserves angle. */
    f.data[0] = (uint8_t)((uint32_t)motor->total_encoder >> 24U);
    f.data[1] = (uint8_t)((uint32_t)motor->total_encoder >> 16U);
    f.data[2] = (uint8_t)((uint32_t)motor->total_encoder >> 8U);
    f.data[3] = (uint8_t)motor->total_encoder;
    f.data[4] = (uint8_t)(motor->speed_rpm >> 8U);
    f.data[5] = (uint8_t)motor->speed_rpm;
    f.data[6] = (uint8_t)motor->current_raw;
    f.data[7] = (uint8_t)((motor->startup_zero_complete ? 1U : 0U) |
                          ((motor->feedback_online ? 1U : 0U) << 1U) |
                          ((motor->trajectory_active ? 1U : 0U) << 2U) |
                          ((motor->trajectory_pending ? 1U : 0U) << 3U) |
                          ((motor->startup_zero_calibrating ? 1U : 0U) << 4U));
    if (BspCan_Send(&f))
        Board_CanFeedbackSent();
    else
        Board_CanCommunicationError();
}
