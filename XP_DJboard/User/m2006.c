
#include "m2006.h"

#include "quintic_planner.h"
#include <math.h>

volatile float m2006_trajectory_max_speed_rad_s = 20.35987756f;
volatile float m2006_trajectory_max_acceleration_rad_s2 = 20.0f;

volatile float m2006_trajectory_time_s = 0.0f;

#include <string.h>

static int16_t m2006_command_current[M2006_MOTOR_COUNT];

static uint16_t M2006_ReadU16(const uint8_t *data)
{
    return ((uint16_t)data[0] << 8U) | data[1];
}

static int32_t M2006_ResolveEncoderDelta(int32_t raw_delta,
                                         int16_t speed_rpm,
                                         int16_t previous_speed_rpm,
                                         uint32_t elapsed_ms)
{
    float expected;
    int32_t wraps;

    if ((elapsed_ms > 0U) && (elapsed_ms <= M2006_ENCODER_MAX_FRAME_GAP_MS))
    {
        expected = ((float)speed_rpm + (float)previous_speed_rpm) * 0.5f *
                   (M2006_ENCODER_COUNT / 60.0f) * ((float)elapsed_ms / 1000.0f);
        wraps = (int32_t)lroundf((expected - (float)raw_delta) / M2006_ENCODER_COUNT);
        if (wraps > M2006_ENCODER_MAX_WRAPS)
            wraps = M2006_ENCODER_MAX_WRAPS;
        else if (wraps < -M2006_ENCODER_MAX_WRAPS)
            wraps = -M2006_ENCODER_MAX_WRAPS;
        return raw_delta + wraps * (int32_t)M2006_ENCODER_COUNT;
    }

    if (raw_delta > 4096)
        raw_delta -= (int32_t)M2006_ENCODER_COUNT;
    else if (raw_delta < -4096)
        raw_delta += (int32_t)M2006_ENCODER_COUNT;
    return raw_delta;
}

static float M2006_Abs(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float M2006_Clamp(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

static bool M2006_HasTravelLimit(const m2006_t *motor)
{
    return motor->startup_zero_complete && motor->max_output_angle_deg > 0.0f;
}

float M2006_ClampPositionDegrees(const m2006_t *motor, float degrees)
{
    if (M2006_HasTravelLimit(motor))
        return M2006_Clamp(degrees, 0.0f, motor->max_output_angle_deg);
    return degrees;
}

static float M2006_ClampOutwardCommand(const m2006_t *motor, float command)
{
    if (M2006_HasTravelLimit(motor) &&
        ((motor->position_rad <= 0.0f && command < 0.0f) ||
         (motor->position_rad >= motor->max_output_angle_deg * M2006_DEG_TO_RAD && command > 0.0f)))
        return 0.0f;
    return command;
}

static void M2006_ResetMotion(m2006_t *motor)
{
    motor->reference_position_rad = motor->position_rad;
    motor->reference_speed_rad_s = 0.0f;
    motor->reference_acceleration_rad_s2 = 0.0f;
    motor->trajectory_start_rad = motor->position_rad;
    motor->trajectory_delta_rad = 0.0f;
    motor->trajectory_duration_s = 0.0f;
    motor->trajectory_elapsed_s = 0.0f;
    motor->speed_reference_valid = false;
    motor->trajectory_pending = false;
    motor->trajectory_active = false;
}

void M2006_StartSoftwareZeroCalibration(m2006_t *motor)
{
    if (motor == NULL)
        return;
    motor->startup_zero_calibrating = true;
    motor->startup_zero_complete = false;
    motor->startup_feedback_stable_frames = 0U;
    motor->zero_stable_frames = 0U;
    motor->startup_zero_speed_sent = false;
    motor->mode = M2006_MODE_STOP;
    motor->target_speed_rad_s = M2006_STARTUP_ZERO_SPEED_RAD_S;
    motor->speed_reference_valid = false;
}

bool M2006_IsSoftwareZeroCalibrated(const m2006_t *motor)
{
    return motor != NULL && motor->startup_zero_complete;
}

void M2006_ResetSoftwareZero(m2006_t *motor)
{
    if (motor == NULL || !motor->received)
        return;
    motor->total_encoder = 0;
    motor->position_rad = 0.0f;
    motor->target_position_rad = 0.0f;
    motor->reference_position_rad = 0.0f;
    motor->trajectory_start_rad = 0.0f;
    PID_Reset(&motor->position_pid);
    PID_Reset(&motor->speed_pid);
    M2006_ResetMotion(motor);
}

void M2006_ResetFeedback(m2006_t *motor)
{
    if (motor == NULL)
    {
        return;
    }

    motor->feedback_online = false;
    motor->feedback_age_cycles = 0U;
    if (!motor->received)
    {
        motor->zero_stable_frames = 0U;
    }
    motor->speed_rad_s = 0.0f;
    motor->current_raw = 0;
    PID_Reset(&motor->position_pid);
    PID_Reset(&motor->speed_pid);
    M2006_ResetMotion(motor);
}

static void M2006_BeginPositionTrajectory(m2006_t *motor)
{
    quintic_plan_t plan;
    float distance = motor->target_position_rad - motor->position_rad;

    Quintic_SetDefaultLimits(motor->recovery_trajectory
                                 ? (m2006_trajectory_max_speed_rad_s * 0.3333333333f)
                                 : m2006_trajectory_max_speed_rad_s,
                             m2006_trajectory_max_acceleration_rad_s2, M2006_MIN_TRAJECTORY_S);
    Quintic_Plan(&plan, motor->position_rad, motor->target_position_rad, motor->speed_rad_s,
                 Quintic_DefaultDuration(motor->target_position_rad - motor->position_rad,
                                         motor->speed_rad_s, motor->trajectory_time_s));
    motor->trajectory_start_rad = motor->position_rad;
    motor->trajectory_delta_rad = distance;
    motor->trajectory_k0 = plan.k0;
    motor->trajectory_duration_s = plan.duration;
    motor->trajectory_elapsed_s = 0.0f;
    motor->reference_position_rad = motor->position_rad;
    motor->reference_speed_rad_s = 0.0f;
    motor->reference_acceleration_rad_s2 = 0.0f;
    motor->trajectory_pending = false;
    motor->trajectory_active = motor->trajectory_duration_s > 0.0f;
    if (motor->trajectory_active)
    {
        motor->reference_speed_rad_s =
            motor->trajectory_delta_rad * motor->trajectory_k0 / motor->trajectory_duration_s;
    }
    else
    {
        motor->reference_position_rad = motor->target_position_rad;
    }
}

static void M2006_UpdatePositionTrajectory(m2006_t *motor, float dt_s)
{
    quintic_plan_t plan;

    if (!motor->trajectory_active)
    {
        motor->reference_position_rad = motor->target_position_rad;
        motor->reference_speed_rad_s = 0.0f;
        motor->reference_acceleration_rad_s2 = 0.0f;
        return;
    }

    if (motor->trajectory_elapsed_s >= motor->trajectory_duration_s)
    {
        motor->reference_position_rad = motor->target_position_rad;
        motor->reference_speed_rad_s = 0.0f;
        motor->reference_acceleration_rad_s2 = 0.0f;
        motor->trajectory_active = false;
        return;
    }

    plan.start = motor->trajectory_start_rad;
    plan.delta = motor->trajectory_delta_rad;
    plan.k0 = motor->trajectory_k0;
    plan.duration = motor->trajectory_duration_s;
    plan.v_scale = plan.delta / plan.duration;
    Quintic_Sample(&plan, motor->trajectory_elapsed_s, &motor->reference_position_rad,
                   &motor->reference_speed_rad_s, &motor->reference_acceleration_rad_s2);
    motor->trajectory_elapsed_s += dt_s;
}

static void M2006_UpdateSpeedRamp(m2006_t *motor, float dt_s)
{
    float delta;
    float step;
    float acceleration_limit = m2006_trajectory_max_acceleration_rad_s2;

    if (!motor->speed_reference_valid)
    {
        motor->reference_speed_rad_s = motor->speed_rad_s;
        motor->speed_reference_valid = true;
    }
    delta = motor->target_speed_rad_s - motor->reference_speed_rad_s;
    step = M2006_Clamp(delta, -acceleration_limit * dt_s, acceleration_limit * dt_s);
    motor->reference_speed_rad_s += step;
    motor->reference_acceleration_rad_s2 = step / dt_s;
    motor->trajectory_active = M2006_Abs(motor->target_speed_rad_s - motor->reference_speed_rad_s) >
                               M2006_TRAJECTORY_EPSILON;
}

HAL_StatusTypeDef M2006_Init(m2006_t *motor, CAN_HandleTypeDef *hcan, uint8_t id, int direction)
{
    if (motor == NULL || hcan == NULL || id == 0U || id > M2006_MOTOR_COUNT)
    {
        return HAL_ERROR;
    }
    m2006_command_current[id - 1U] = 0;
    memset(motor, 0, sizeof(*motor));
    motor->hcan = hcan;
    motor->id = id;
    motor->direction = (direction < 0) ? -1 : 1;
    motor->output_ratio = 1.0f;
    motor->trajectory_enabled = true;
    PID_Init(&motor->position_pid, M2006_POSITION_KP, M2006_POSITION_KI, M2006_POSITION_KD,
             m2006_trajectory_max_speed_rad_s, M2006_POSITION_INTEGRAL_LIMIT);
    PID_Init(&motor->speed_pid, M2006_SPEED_KP, M2006_SPEED_KI, M2006_SPEED_KD,
             M2006_SPEED_OUTPUT_LIMIT, M2006_SPEED_INTEGRAL_LIMIT);
    PID_SetIntegralSeparationRange(&motor->position_pid, M2006_POSITION_I_FULL,
                                   M2006_POSITION_I_SEPARATION);
    PID_SetIntegralSeparationRange(&motor->speed_pid, M2006_SPEED_I_FULL, M2006_SPEED_I_SEPARATION);
    M2006_ResetMotion(motor);
    return HAL_OK;
}

bool M2006_OnFrame(m2006_t *motor, const can_frame_t *frame)
{
    int32_t difference;
    bool first_feedback;
    bool feedback_needs_reanchor;
    uint32_t elapsed_ms;

    if (motor == NULL || frame == NULL || frame->hcan != motor->hcan ||
        frame->id_type != CAN_ID_STD || (frame->id != (0x200U + motor->id)) ||
        (frame->length != 8U))
    {
        return false;
    }

    first_feedback = !motor->received;
    feedback_needs_reanchor = motor->received && !motor->feedback_online;
    motor->encoder = M2006_ReadU16(&frame->data[0]);
    motor->speed_rpm = (int16_t)M2006_ReadU16(&frame->data[2]);
    motor->current_raw =
        (int16_t)(motor->direction * (float)(int16_t)M2006_ReadU16(&frame->data[4]));
    motor->temperature_c = frame->data[6];
    motor->feedback_age_cycles = 0U;

    elapsed_ms = frame->timestamp_ms - motor->last_feedback_timestamp_ms;
    if (motor->received && elapsed_ms > M2006_ENCODER_MAX_FRAME_GAP_MS)
        feedback_needs_reanchor = true;
    difference = (int32_t)motor->encoder - motor->last_encoder;
    difference = M2006_ResolveEncoderDelta(difference, motor->speed_rpm,
                                           motor->last_speed_rpm, elapsed_ms);

    /* 反馈中断期间无法知道转子实际走过的角度，恢复反馈时重新锚定当前编码器值。 */
    if (feedback_needs_reanchor)
    {
        motor->last_encoder = motor->encoder;
        difference = 0;
    }

    if (!motor->received)
    {

        motor->last_encoder = motor->encoder;
        motor->total_encoder = 0;
				motor->received = true;
        motor->startup_feedback_stable_frames = 1U;
        motor->zero_stable_frames = 0U;
        difference = 0;
    }
    else
    {
        motor->total_encoder += difference;
    }
    if (!first_feedback && motor->startup_zero_calibrating && !motor->startup_zero_speed_sent)
    {
        if (motor->encoder == motor->last_encoder)
        {
            if (motor->startup_feedback_stable_frames < M2006_ZERO_STABLE_FRAMES)
                motor->startup_feedback_stable_frames++;
        }
        else
        {
            motor->startup_feedback_stable_frames = 0U;
        }
        if (motor->startup_feedback_stable_frames >= M2006_ZERO_STABLE_FRAMES)
        {
            motor->startup_zero_speed_sent = true;
            motor->zero_stable_frames = 0U;
            motor->mode = M2006_MODE_SPEED;
            motor->target_speed_rad_s = M2006_STARTUP_ZERO_SPEED_RAD_S;
            motor->speed_reference_valid = false;
        }
    }
    else if (motor->startup_zero_calibrating && motor->startup_zero_speed_sent)
    {
        if (motor->encoder == motor->last_encoder)
        {
            if (motor->zero_stable_frames < M2006_ZERO_STABLE_FRAMES)
                motor->zero_stable_frames++;
        }
        else
        {
            motor->zero_stable_frames = 0U;
        }
    }
    motor->last_encoder = motor->encoder;
    motor->last_speed_rpm = motor->speed_rpm;
    motor->last_feedback_timestamp_ms = frame->timestamp_ms;
    motor->position_rad = motor->direction * (float)motor->total_encoder * TWO_PI /
                          (M2006_ENCODER_COUNT * M2006_REDUCTION_RATIO);
    motor->speed_rad_s =
        motor->direction * (float)motor->speed_rpm * RPM_TO_RAD_S / M2006_REDUCTION_RATIO;

    if (first_feedback)
    {
        if (motor->startup_zero_calibrating)
        {
            motor->mode = M2006_MODE_STOP;
        }
        else
        {
            motor->mode = M2006_MODE_POSITION;
            motor->target_position_rad = 0.0f;
            motor->reference_position_rad = 0.0f;
            motor->reference_speed_rad_s = 0.0f;
            motor->reference_acceleration_rad_s2 = 0.0f;
            motor->trajectory_pending = false;
            motor->trajectory_active = false;
            motor->startup_hold_active = true;
        }
    }
    if (feedback_needs_reanchor && motor->received)
    {
        if (motor->mode == M2006_MODE_POSITION)
        {
            motor->target_position_rad = motor->position_rad;
        }
        else if ((motor->mode == M2006_MODE_SPEED) || (motor->mode == M2006_MODE_DAMPING))
        {
            motor->target_speed_rad_s = 0.0f;
        }
        else if (motor->mode == M2006_MODE_CURRENT)
        {
            motor->target_current_a = 0.0f;
        }
        PID_Reset(&motor->position_pid);
        PID_Reset(&motor->speed_pid);
        M2006_ResetMotion(motor);
    }
    motor->feedback_online = true;
    motor->feedback_age_cycles = 0U;
    return true;
}

void M2006_SetTargetDeferred(m2006_t *motor, m2006_mode_t mode, float target)
{
    if (motor->startup_zero_calibrating)
    {
        motor->mode = M2006_MODE_SPEED;
        motor->target_speed_rad_s = M2006_STARTUP_ZERO_SPEED_RAD_S;
        return;
    }

    /* 回零后先守住 5 度起动位；主控一旦下发位置或速度指令就交还控制权。
       原先只认位置指令，主控在 STP23L 抓取阶段下发的速度指令会被这里静默丢弃，
       上吸盘就只停在 5 度不动。 */
    if (motor->startup_hold_active && (mode != M2006_MODE_POSITION) &&
        (mode != M2006_MODE_SPEED))
    {
        return;
    }

    bool mode_changed = mode != motor->mode;
    bool target_changed;
    float target_position_rad = 0.0f;

    if (mode == M2006_MODE_POSITION)
    {
        motor->startup_hold_active = false;
        target = M2006_ClampPositionDegrees(motor, target);
        target_position_rad = target * M2006_DEG_TO_RAD * motor->output_ratio;
        if (M2006_HasTravelLimit(motor))
            target_position_rad = M2006_Clamp(target_position_rad, 0.0f,
                                              motor->max_output_angle_deg * M2006_DEG_TO_RAD);
    }

    if (mode != M2006_MODE_POSITION)
    {
        motor->startup_hold_active = false;
    }

    if (mode == M2006_MODE_POSITION)
    {
        target_changed =
            mode_changed || (M2006_Abs(motor->target_position_rad - target_position_rad) >
                             M2006_TRAJECTORY_EPSILON);
    }
    else if ((mode == M2006_MODE_SPEED) || (mode == M2006_MODE_DAMPING))
    {
        target_changed = mode_changed ||
                         (M2006_Abs(motor->target_speed_rad_s - target) > M2006_TRAJECTORY_EPSILON);
    }
    else
    {
        target_changed = mode_changed ||
                         (M2006_Abs(motor->target_current_a - target) > M2006_TRAJECTORY_EPSILON);
    }

    if (mode_changed)
    {
        PID_Reset(&motor->position_pid);
        PID_Reset(&motor->speed_pid);
        M2006_ResetMotion(motor);
    }

    motor->mode = mode;
    motor->target = target;
    if (mode == M2006_MODE_POSITION)
    {
        motor->target_position_rad = target_position_rad;
        if (target_changed)
        {
            if (motor->trajectory_enabled)
            {
                motor->trajectory_pending = true;
            }
            else
            {
                motor->reference_position_rad = target_position_rad;
                motor->reference_speed_rad_s = 0.0f;
                motor->reference_acceleration_rad_s2 = 0.0f;
                motor->trajectory_pending = false;
                motor->trajectory_active = false;
            }
        }
        motor->speed_reference_valid = false;
    }
    else if (mode == M2006_MODE_SPEED)
    {
        motor->target_speed_rad_s = target;
        motor->trajectory_pending = false;
        if (mode_changed)
        {
            motor->speed_reference_valid = false;
        }
    }
    else if (mode == M2006_MODE_DAMPING)
    {
        motor->target_speed_rad_s = target;
        motor->trajectory_pending = false;
        motor->trajectory_active = false;
        motor->speed_reference_valid = false;
    }
    else if (mode == M2006_MODE_CURRENT)
    {
        motor->target_current_a = target;
        motor->trajectory_pending = false;
        motor->trajectory_active = false;
        motor->speed_reference_valid = false;
    }
    else
    {
        motor->target_current_a = 0.0f;
        motor->target_speed_rad_s = 0.0f;
        motor->trajectory_pending = false;
        motor->trajectory_active = false;
        motor->speed_reference_valid = false;
    }
}

void M2006_SetTarget(m2006_t *motor, m2006_mode_t mode, float target)
{
    if (motor && motor->target_sink)
    {
        motor->target_sink(motor, (int)mode, target, 0.0f);
        return;
    }

    M2006_SetTargetDeferred(motor, mode, target);
    {
        can_frame_t frame;
        uint8_t index = (uint8_t)(motor->id - 1U);
        uint8_t group_offset = (motor->id <= 4U) ? 0U : 4U;
        uint8_t first_id = (motor->id <= 4U) ? 1U : 5U;

        m2006_command_current[index] =
            (motor->received)
                ? M2006_Calc(motor, M2006_TARGET_UPDATE_PERIOD_S)
                : 0;
        M2006_BuildGroupFrame(first_id, &m2006_command_current[group_offset], &frame);
        frame.hcan = motor->hcan;
        (void)BspCan_Send(&frame);
    }
}

/* 只算电流、不发帧：算完由调用者在本周期末尾统一发一�?0x200�?*/
int16_t M2006_Update(m2006_t *motor, float dt_s)
{
    uint8_t index;

    if (motor == NULL)
    {
        return 0;
    }

    if (motor->feedback_online)
    {
        if (motor->feedback_age_cycles < UINT16_MAX)
            motor->feedback_age_cycles++;
        if (motor->feedback_age_cycles >= M2006_FEEDBACK_TIMEOUT_CYCLES)
        {
            motor->feedback_online = false;
            PID_Reset(&motor->position_pid);
            PID_Reset(&motor->speed_pid);
        }
    }

    index = (uint8_t)(motor->id - 1U);
    m2006_command_current[index] =
        motor->received ? M2006_Calc(motor, dt_s) : 0;
    return m2006_command_current[index];
}

/* 一�?0x200 一次带 4 个电机的电流：一个控制周期只调用一次，
   不要每台电机各发一帧（�?ID �?TX 邮箱，实测每周期只出去一帧）�?*/
bool M2006_SendGroup(CAN_HandleTypeDef *hcan, uint8_t first_id)
{
    can_frame_t frame;
    uint8_t group_offset;

    if (hcan == NULL || (first_id != 1U && first_id != 5U))
    {
        return false;
    }
    group_offset = (first_id == 1U) ? 0U : 4U;
    M2006_BuildGroupFrame(first_id, &m2006_command_current[group_offset], &frame);
    frame.hcan = hcan;
    return BspCan_Send(&frame);
}

/* 兼容旧调用：单台电机自己�?+ 自己发（只在没有组发送的场合使用）�?*/
void M2006_Service(m2006_t *motor, float dt_s)
{
    if (motor == NULL)
    {
        return;
    }
    (void)M2006_Update(motor, dt_s);
    (void)M2006_SendGroup(motor->hcan, (motor->id <= 4U) ? 1U : 5U);
}

bool M2006_Stop(m2006_t *motor)
{
    if (motor == NULL)
    {
        return false;
    }

    M2006_BuildSpecial(motor, M2006_DISABLE);
    M2006_SetTarget(motor, M2006_MODE_STOP, 0.0f);
    return true;
}

void M2006_SetPositionDegrees(m2006_t *motor, float degrees)
{
    M2006_SetTarget(motor, M2006_MODE_POSITION, degrees);
}

int16_t M2006_Calc(m2006_t *motor, float dt_s)
{
    motor->position_pid.output_limit = m2006_trajectory_max_speed_rad_s;
    float target_speed;
    float current;
    float current_raw;
    float limited_current;

    if (motor->startup_zero_calibrating)
    {
        if (!motor->startup_zero_speed_sent)
            return 0;


        if (motor->zero_stable_frames >= M2006_ZERO_STABLE_FRAMES)
        {
            M2006_ResetSoftwareZero(motor);
            motor->startup_zero_calibrating = false;
            motor->startup_zero_complete = true;
            M2006_SetTargetDeferred(motor, M2006_MODE_POSITION, 5.0f);
            /* 锁住 5 度起动位，直到主控下发位置指令再交还控制权。 */
            motor->startup_hold_active = true;
            return 0;
        }
        motor->mode = M2006_MODE_SPEED;
        motor->target_speed_rad_s = M2006_STARTUP_ZERO_SPEED_RAD_S;
        M2006_UpdateSpeedRamp(motor, dt_s);
        current =
            PID_Calc(&motor->speed_pid, motor->reference_speed_rad_s, motor->speed_rad_s, dt_s);
        goto m2006_output_current;
    }

    if (motor->mode == M2006_MODE_STOP)
    {
        return 0;
    }

    if (motor->mode == M2006_MODE_CURRENT)
    {
        current = motor->target_current_a;
    }
    else if (motor->mode == M2006_MODE_DAMPING)
    {
        target_speed = M2006_ClampOutwardCommand(motor, motor->target_speed_rad_s);
        current = M2006_Clamp(M2006_DAMPING_GAIN_A_PER_RAD_S * (target_speed - motor->speed_rad_s),
                              -M2006_DAMPING_CURRENT_LIMIT_A, M2006_DAMPING_CURRENT_LIMIT_A);
    }
    else if (motor->mode == M2006_MODE_SPEED)
    {
        M2006_UpdateSpeedRamp(motor, dt_s);
        motor->reference_speed_rad_s =
            M2006_ClampOutwardCommand(motor, motor->reference_speed_rad_s);
        current =
            PID_Calc(&motor->speed_pid, motor->reference_speed_rad_s, motor->speed_rad_s, dt_s);
    }
    else if (motor->mode == M2006_MODE_POSITION)
    {
        float speed_limit = m2006_trajectory_max_speed_rad_s;
        if (motor->trajectory_enabled)
        {
            if (motor->trajectory_pending)
            {
                M2006_BeginPositionTrajectory(motor);
            }
            M2006_UpdatePositionTrajectory(motor, dt_s);
        }
        else
        {
            motor->trajectory_pending = false;
            motor->trajectory_active = false;
            motor->reference_position_rad = motor->target_position_rad;
            motor->reference_speed_rad_s = 0.0f;
            motor->reference_acceleration_rad_s2 = 0.0f;
        }
        if (M2006_HasTravelLimit(motor))
        {
            float max_angle_rad = motor->max_output_angle_deg * M2006_DEG_TO_RAD;
            if ((motor->reference_position_rad <= 0.0f && motor->reference_speed_rad_s < 0.0f) ||
                (motor->reference_position_rad >= max_angle_rad &&
                 motor->reference_speed_rad_s > 0.0f))
                motor->reference_speed_rad_s = 0.0f;
            motor->reference_position_rad =
                M2006_Clamp(motor->reference_position_rad, 0.0f, max_angle_rad);
        }
        target_speed = motor->reference_speed_rad_s + PID_Calc(&motor->position_pid,
                                                               motor->reference_position_rad,
                                                               motor->position_rad, dt_s);
        target_speed = M2006_Clamp(target_speed, -speed_limit, speed_limit);
        target_speed = M2006_ClampOutwardCommand(motor, target_speed);
        current = PID_Calc(&motor->speed_pid, target_speed, motor->speed_rad_s, dt_s);
    }
    else
    {
        return 0;
    }
    limited_current = M2006_ClampOutwardCommand(motor, current);
    if (limited_current != current)
        PID_Reset(&motor->speed_pid);
    current = limited_current;

    m2006_output_current:
    current_raw = motor->direction * current / M2006_CURRENT_SCALE;

    if (current_raw > M2006_CURRENT_RAW_LIMIT)
    {
        current_raw = M2006_CURRENT_RAW_LIMIT;
    }
    else if (current_raw < -M2006_CURRENT_RAW_LIMIT)
    {
        current_raw = -M2006_CURRENT_RAW_LIMIT;
    }
    if (current_raw >= 0.0f)
    {
        return (int16_t)(current_raw + 0.5f);
    }
    return (int16_t)(current_raw - 0.5f);
}

void M2006_GetPositionDegrees(const m2006_t *motor, volatile float *position_degrees)
{
    if (position_degrees != NULL)
    {
        *position_degrees = (motor == NULL) ? 0.0f : motor->position_rad * 57.2957795131f;
    }
}

void M2006_BuildGroupFrame(uint8_t first_id, const int16_t current[4], can_frame_t *frame)
{
    uint8_t index;

    memset(frame, 0, sizeof(*frame));
    frame->id = (first_id == 1U) ? 0x200U : 0x1FFU;
    frame->length = 8U;
    for (index = 0U; index < 4U; index++)
    {
        frame->data[index * 2U] = (uint8_t)(current[index] >> 8U);
        frame->data[index * 2U + 1U] = (uint8_t)current[index];
    }
}

void M2006_BuildSpecial(m2006_t *motor, uint8_t command)
{
    if (motor == NULL)
    {
        return;
    }
    PID_Reset(&motor->position_pid);
    PID_Reset(&motor->speed_pid);
    M2006_ResetMotion(motor);
    if (command == M2006_DISABLE)
    {
        motor->startup_hold_active = false;
        motor->mode = M2006_MODE_STOP;
        motor->target_current_a = 0.0f;
        motor->target_speed_rad_s = 0.0f;
        motor->target_position_rad = motor->position_rad;
    }
}

