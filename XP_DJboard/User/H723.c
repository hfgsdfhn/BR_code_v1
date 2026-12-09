#include "bsp_can.h"
#include "can.h"
#include "m2006.h"
#include "my_main.h"
#include "../../Master/User/Mechanism/Upper/cup_config.h"
#include <stdint.h>
#include <math.h>
#include <string.h>
#define XP_DJBOARD_CMD_ID 0x300U
#define XP_DJBOARD_FB_ID_BASE 0x311U
#define XP_DJBOARD_J4310_CMD_ID 0x302U
#define XP_DJBOARD_J4310_FB_ID 0x313U
static void ConfigureMotor(m2006_t *motor, float max_angle_deg, float trajectory_time_s, bool trajectory_enabled,
                           const pid_t *position_gains, const pid_t *speed_gains)
{
    motor->max_output_angle_deg = max_angle_deg;
    motor->trajectory_time_s = trajectory_time_s;
    motor->trajectory_enabled = trajectory_enabled;
    motor->position_pid.kp = position_gains->kp;
    motor->position_pid.ki = position_gains->ki;
    motor->position_pid.kd = position_gains->kd;
    motor->speed_pid.kp = speed_gains->kp;
    motor->speed_pid.ki = speed_gains->ki;
    motor->speed_pid.kd = speed_gains->kd;
}

void XpDjBoard_H723_ApplyLocalConfig(m2006_t motors[2])
{
    if (!motors)
        return;
    ConfigureMotor(&motors[0], BR_M2006_UPPER_CUP_ID2_MAX_DEG, BR_M2006_CUP0_TRAJECTORY_TIME_S,
                   BR_M2006_CUP0_USE_QUINTIC != 0U,
                   &(pid_t){.kp = BR_M2006_CUP0_POSITION_KP, .ki = BR_M2006_CUP0_POSITION_KI, .kd = BR_M2006_CUP0_POSITION_KD},
                   &(pid_t){.kp = BR_M2006_CUP0_SPEED_KP, .ki = BR_M2006_CUP0_SPEED_KI, .kd = BR_M2006_CUP0_SPEED_KD});
    ConfigureMotor(&motors[1], BR_M2006_CUP_ID3_MAX_DEG, BR_M2006_CUP1_TRAJECTORY_TIME_S,
                   BR_M2006_CUP1_USE_QUINTIC != 0U,
                   &(pid_t){.kp = BR_M2006_CUP1_POSITION_KP, .ki = BR_M2006_CUP1_POSITION_KI, .kd = BR_M2006_CUP1_POSITION_KD},
                   &(pid_t){.kp = BR_M2006_CUP1_SPEED_KP, .ki = BR_M2006_CUP1_SPEED_KI, .kd = BR_M2006_CUP1_SPEED_KD});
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
        if (i == 1U && mode == M2006_MODE_POSITION)
        {
            float current = motors[i].position_rad / M2006_DEG_TO_RAD;
            motors[i].trajectory_time_s =
                (target > 100.0f || (target <= 10.0f && current > 100.0f))
                    ? BR_M2006_CUP1_ROTATION_TRAJECTORY_TIME_S
                    : BR_M2006_CUP1_TRAJECTORY_TIME_S;
        }
        if (!motors[i].startup_zero_complete)
        {
            if (!motors[i].startup_zero_calibrating)
                M2006_StartSoftwareZeroCalibration(&motors[i]);
            continue;
        }
        M2006_SetTargetDeferred(&motors[i], mode, target);
    }
    Board_CanHostFrameParsed();
}
void XpDjBoard_H723_OnJ4310HostFrame(const can_frame_t *frame, j4310_t *motor)
{
    if (!frame || !motor || frame->hcan != &hcan1 || frame->id_type != CAN_ID_STD ||
        frame->id != XP_DJBOARD_J4310_CMD_ID || frame->length < 3U)
        return;

    int16_t raw = (int16_t)((uint16_t)frame->data[0] | ((uint16_t)frame->data[1] << 8U));
    float target_degrees = Board_CupJ4310StartupLock() ? 0.0f : ((float)raw * 0.1f);

    /* 小板 J4310 永远保持 MIT 位置控制，不接收 PA4 零点复位请求。 */
    J4310_SetTargetMIT(motor, J4310_MODE_MIT, 0.0f, target_degrees);
}

void XpDjBoard_H723_SendJ4310Feedback(const j4310_t *motor)
{
    can_frame_t f = {0};
    if (!motor || !motor->feedback.received)
        return;
    int16_t position = (int16_t)(motor->feedback.position_rad / J4310_DEG_TO_RAD * 10.0f);
    int16_t speed = (int16_t)(motor->feedback.speed_rad_s * 100.0f);
    int16_t torque = (int16_t)(motor->feedback.torque_nm * 100.0f);
    f.hcan = &hcan1; f.id_type = CAN_ID_STD; f.id = XP_DJBOARD_J4310_FB_ID; f.length = 8U;
    f.data[0] = (uint8_t)(position >> 8U); f.data[1] = (uint8_t)position;
    f.data[2] = (uint8_t)(speed >> 8U); f.data[3] = (uint8_t)speed;
    f.data[4] = (uint8_t)(torque >> 8U); f.data[5] = (uint8_t)torque;
    f.data[6] = motor->feedback.state;
    (void)BspCan_Send(&f);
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
    /* The host uses counts relative to the homed position. */
    uint32_t position_counts = (uint32_t)(motor->total_encoder - motor->zero_encoder);
    f.data[0] = (uint8_t)(position_counts >> 24U);
    f.data[1] = (uint8_t)(position_counts >> 16U);
    f.data[2] = (uint8_t)(position_counts >> 8U);
    f.data[3] = (uint8_t)position_counts;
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
