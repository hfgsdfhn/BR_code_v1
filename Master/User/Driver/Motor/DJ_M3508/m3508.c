
#include "m3508.h"

#include <math.h>
#include "quintic_planner.h"

volatile float m3508_trajectory_max_speed_rad_s = 50.4757f;
volatile float m3508_trajectory_max_acceleration_rad_s2 = 251.328f;

#include <string.h>

static int16_t m3508_command_current[M3508_MOTOR_COUNT];

static uint16_t M3508_ReadU16(const uint8_t *data)
{
    return ((uint16_t)data[0] << 8U) | data[1];
}

static float M3508_Abs(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float M3508_Clamp(float value, float minimum, float maximum)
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

/* 编码器只有 8192 线，两帧之间转过半圈以上时，单靠 ±4096 判断会整圈丢掉
   或多算：输出端正好是 360 / 19.2032 = 18.75 度，看起来就是“回零后差了
   20 度”。按当前 50.4757 rad/s 的输出限速，2 ms 一帧就转过约 0.32 圈，
   只要漏掉一帧，原始差值就超过 4096。这里用同一帧里电调回报的转速推算这
   段时间应走过多少计数，再决定补几圈，反馈间隔抖动或丢帧时也不会静默丢圈。 */
static int32_t M3508_ResolveEncoderDelta(int32_t raw_delta,
                                         int16_t speed_rpm,
                                         int16_t previous_speed_rpm,
                                         float dt_s)
{
    float expected;
    int32_t wraps;

    if ((dt_s > 0.0f) && (dt_s <= M3508_ENCODER_MAX_FRAME_GAP_S))
    {
        expected = ((float)speed_rpm + (float)previous_speed_rpm) * 0.5f *
                    (M3508_ENCODER_COUNT / 60.0f) * dt_s;
        wraps = (int32_t)lroundf((expected - (float)raw_delta) / M3508_ENCODER_COUNT);
        if (wraps > M3508_ENCODER_MAX_WRAPS)
        {
            wraps = M3508_ENCODER_MAX_WRAPS;
        }
        else if (wraps < -M3508_ENCODER_MAX_WRAPS)
        {
            wraps = -M3508_ENCODER_MAX_WRAPS;
        }
        return raw_delta + (wraps * (int32_t)M3508_ENCODER_COUNT);
    }

    /* 没有可用时基（首帧 / 长时间断线）时退回单圈假设。 */
    if (raw_delta > 4096)
    {
        raw_delta -= (int32_t)M3508_ENCODER_COUNT;
    }
    else if (raw_delta < -4096)
    {
        raw_delta += (int32_t)M3508_ENCODER_COUNT;
    }
    return raw_delta;
}

static void M3508_TimeBaseInit(void)
{
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0U;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
}

static uint32_t M3508_NowCycles(void)
{
    return DWT->CYCCNT;
}

static void M3508_ResetMotion(m3508_t *motor)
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

void M3508_StartSoftwareZeroCalibration(m3508_t *motor)
{
    if (motor == NULL)
        return;
    motor->startup_zero_calibrating = true;
    motor->startup_zero_complete = false;
    motor->zero_stable_frames = 0U;
    motor->mode = M3508_MODE_SPEED;
    motor->target_speed_rad_s = M3508_STARTUP_ZERO_SPEED_RAD_S;
    motor->speed_reference_valid = false;
}

bool M3508_IsSoftwareZeroCalibrated(const m3508_t *motor)
{
    return motor != NULL && motor->startup_zero_complete;
}
void M3508_ResetSoftwareZero(m3508_t *motor)
{
    if (motor == NULL || !motor->received)
        return;
    motor->zero_encoder = motor->total_encoder;
    motor->last_speed_rpm = motor->speed_rpm;
    motor->position_rad = 0.0f;
    motor->target_position_rad = 0.0f;
    motor->reference_position_rad = 0.0f;
    motor->trajectory_start_rad = 0.0f;
    PID_Reset(&motor->position_pid);
    PID_Reset(&motor->speed_pid);
    PID_Reset(&motor->damping_pid);
    M3508_ResetMotion(motor);
}

void M3508_ResetFeedback(m3508_t *motor)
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
    PID_Reset(&motor->damping_pid);
    M3508_ResetMotion(motor);
}

static void M3508_BeginPositionTrajectory(m3508_t *motor)
{
    quintic_plan_t plan;
    float distance = motor->target_position_rad - motor->position_rad;

    Quintic_SetDefaultLimits(motor->recovery_trajectory ? (m3508_trajectory_max_speed_rad_s * 0.3333333333f) : m3508_trajectory_max_speed_rad_s, m3508_trajectory_max_acceleration_rad_s2,
                             M3508_MIN_TRAJECTORY_S);
    Quintic_Plan(&plan, motor->position_rad, motor->target_position_rad, motor->speed_rad_s, Quintic_DefaultDuration(motor->target_position_rad - motor->position_rad, motor->speed_rad_s, motor->trajectory_time_s));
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

static void M3508_UpdatePositionTrajectory(m3508_t *motor, float dt_s)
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
    Quintic_Sample(&plan, motor->trajectory_elapsed_s, &motor->reference_position_rad, &motor->reference_speed_rad_s,
                   &motor->reference_acceleration_rad_s2);
    motor->trajectory_elapsed_s += dt_s;
}

static void M3508_UpdateSpeedRamp(m3508_t *motor, float dt_s)
{
    float delta;
    float step;
    float acceleration_limit = m3508_trajectory_max_acceleration_rad_s2;

    if (!motor->speed_reference_valid)
    {
        motor->reference_speed_rad_s = motor->speed_rad_s;
        motor->speed_reference_valid = true;
    }
    delta = motor->target_speed_rad_s - motor->reference_speed_rad_s;
    step = M3508_Clamp(delta, -acceleration_limit * dt_s, acceleration_limit * dt_s);
    motor->reference_speed_rad_s += step;
    motor->reference_acceleration_rad_s2 = step / dt_s;
    motor->trajectory_active =
        M3508_Abs(motor->target_speed_rad_s - motor->reference_speed_rad_s) > M3508_TRAJECTORY_EPSILON;
}

HAL_StatusTypeDef M3508_Init(m3508_t *motor,
                             FDCAN_HandleTypeDef *hcan,
                             uint8_t id,
                             int direction)
{
    if (motor == NULL || hcan == NULL || id == 0U || id > M3508_MOTOR_COUNT)
    {
        return HAL_ERROR;
    }
    m3508_command_current[id - 1U] = 0;
    memset(motor, 0, sizeof(*motor));
    M3508_TimeBaseInit();
    motor->hcan = hcan;
    motor->id = id;
    motor->direction = (direction < 0) ? -1 : 1;
    PID_Init(&motor->position_pid, M3508_POSITION_KP, M3508_POSITION_KI, M3508_POSITION_KD, m3508_trajectory_max_speed_rad_s, M3508_POSITION_INTEGRAL_LIMIT);
    PID_Init(&motor->speed_pid, M3508_SPEED_KP, M3508_SPEED_KI, M3508_SPEED_KD, M3508_SPEED_OUTPUT_LIMIT, M3508_SPEED_INTEGRAL_LIMIT);
    PID_Init(&motor->damping_pid, 0.0f, 0.0f, motor->speed_pid.kd, motor->speed_pid.output_limit, 0.0f);
    PID_SetIntegralSeparationRange(&motor->position_pid, M3508_POSITION_I_FULL, M3508_POSITION_I_SEPARATION);
    PID_SetIntegralSeparationRange(&motor->speed_pid, M3508_SPEED_I_FULL, M3508_SPEED_I_SEPARATION);
    M3508_ResetMotion(motor);
    return HAL_OK;
}

bool M3508_OnFrame(m3508_t *motor,
                   const can_frame_t *frame)
{
    int32_t difference;
    uint32_t now_cycle;
    float dt_s;
    bool first_feedback;
    bool feedback_needs_reanchor;
    bool feedback_gap_too_long;

    if (motor == NULL || frame == NULL || frame->hfdcan != motor->hcan || frame->id_type != FDCAN_STANDARD_ID || (frame->id != (0x200U + motor->id)) ||
        (frame->length != 8U))
    {
        return false;
    }

    first_feedback = !motor->received;
    feedback_needs_reanchor = false;
    motor->encoder = M3508_ReadU16(&frame->data[0]);
    motor->speed_rpm = (int16_t)M3508_ReadU16(&frame->data[2]);
    motor->current_raw = (int16_t)(motor->direction * (float)(int16_t)M3508_ReadU16(&frame->data[4]));

    motor->temperature_c = frame->data[6];
    motor->feedback_age_cycles = 0U;

    difference = (int32_t)motor->encoder - (int32_t)motor->last_encoder;
    now_cycle = (frame->rx_cycle != 0U) ? frame->rx_cycle : M3508_NowCycles();
    dt_s = 0.0f;
    if (motor->received)
    {
        dt_s = (float)(now_cycle - motor->last_frame_cycle) / (float)SystemCoreClock;
    }
    motor->last_frame_cycle = now_cycle;
    feedback_gap_too_long = motor->received &&
                           ((dt_s <= 0.0f) || (dt_s > M3508_ENCODER_MAX_FRAME_GAP_S));
    if (feedback_gap_too_long)
    {
        /* A long gap has unknown motion. Re-anchor the raw encoder. */
        feedback_needs_reanchor = true;
    }
    difference = M3508_ResolveEncoderDelta(difference, motor->speed_rpm, motor->last_speed_rpm, dt_s);
    if ((difference > 4096) || (difference < -4096))
    {
        /* 这一帧的真实位移超过半圈，旧算法在这里会静默丢/多累加一圈。 */
        motor->encoder_alias_events++;
    }

    /* 断线期间无法知道转子实际走过的角度，恢复反馈时重新锚定。 */
    if (feedback_needs_reanchor)
    {
        motor->last_encoder = motor->encoder;
        difference = 0;
    }

    if (!motor->received)
    {

        motor->last_encoder = motor->encoder;
        motor->total_encoder = 0;
        motor->zero_stable_frames = 1U;
        motor->received = true;
        difference = 0;
    }
    else
    {
        motor->total_encoder += difference;
    }
    if (motor->startup_zero_calibrating)
    {
        if (motor->encoder == motor->last_encoder)
        {
            if (motor->zero_stable_frames < M3508_ZERO_STABLE_FRAMES)
                motor->zero_stable_frames++;
        }
        else
        {
            motor->zero_stable_frames = 0U;
        }
    }
    motor->last_encoder = motor->encoder;
    motor->last_speed_rpm = motor->speed_rpm;
    motor->position_rad =
        motor->direction * (float)(motor->total_encoder - motor->zero_encoder) * TWO_PI / (M3508_ENCODER_COUNT * M3508_REDUCTION_RATIO);
    motor->speed_rad_s = motor->direction * (float)motor->speed_rpm * RPM_TO_RAD_S / M3508_REDUCTION_RATIO;

    if (first_feedback)
    {
        if (motor->startup_zero_calibrating)
        {
            motor->mode = M3508_MODE_SPEED;
            motor->target_speed_rad_s = M3508_STARTUP_ZERO_SPEED_RAD_S;
            motor->speed_reference_valid = false;
        }
        else
        {
            motor->mode = M3508_MODE_POSITION;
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
        if (motor->mode == M3508_MODE_POSITION)
        {
            motor->target_position_rad = motor->position_rad;
        }
        else if ((motor->mode == M3508_MODE_SPEED) || (motor->mode == M3508_MODE_DAMPING))
        {
            motor->target_speed_rad_s = 0.0f;
        }
        else if (motor->mode == M3508_MODE_CURRENT)
        {
            motor->target_current_a = 0.0f;
        }
        PID_Reset(&motor->position_pid);
        PID_Reset(&motor->speed_pid);
        PID_Reset(&motor->damping_pid);
        M3508_ResetMotion(motor);
    }
    motor->feedback_online = true;
    motor->feedback_age_cycles = 0U;
    return true;
}

void M3508_SetTargetDeferred(m3508_t *motor,
                     m3508_mode_t mode,
                     float target)
{
    if (motor->startup_zero_calibrating)
    {
        motor->mode = M3508_MODE_SPEED;
        motor->target_speed_rad_s = M3508_STARTUP_ZERO_SPEED_RAD_S;
        return;
    }

    bool mode_changed = mode != motor->mode;
    bool target_changed;
    float target_position_rad = target * M3508_DEG_TO_RAD;

    if (mode != M3508_MODE_POSITION)
    {
        motor->startup_hold_active = false;
    }

    if (mode == M3508_MODE_POSITION)
    {
        target_changed =
            mode_changed || (M3508_Abs(motor->target_position_rad - target_position_rad) > M3508_TRAJECTORY_EPSILON);
    }
    else if ((mode == M3508_MODE_SPEED) || (mode == M3508_MODE_DAMPING))
    {
        target_changed = mode_changed || (M3508_Abs(motor->target_speed_rad_s - target) > M3508_TRAJECTORY_EPSILON);
    }
    else
    {
        target_changed = mode_changed || (M3508_Abs(motor->target_current_a - target) > M3508_TRAJECTORY_EPSILON);
    }

    if (mode_changed)
    {
        PID_Reset(&motor->position_pid);
        PID_Reset(&motor->speed_pid);
        PID_Reset(&motor->damping_pid);
        M3508_ResetMotion(motor);
    }

    motor->mode = mode;
    if (mode == M3508_MODE_POSITION)
    {
        motor->target_position_rad = target_position_rad;
        if (target_changed)
        {
            motor->trajectory_pending = true;
        }
        motor->speed_reference_valid = false;
    }
    else if (mode == M3508_MODE_SPEED)
    {
        motor->target_speed_rad_s = target;
        motor->trajectory_pending = false;
        if (mode_changed)
        {
            motor->speed_reference_valid = false;
        }
    }
    else if (mode == M3508_MODE_DAMPING)
    {
        motor->target_speed_rad_s = target;
        motor->trajectory_pending = false;
        motor->trajectory_active = false;
        motor->speed_reference_valid = false;
    }
    else if (mode == M3508_MODE_CURRENT)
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

void M3508_SetTarget(m3508_t *motor, m3508_mode_t mode, float target)
{
    if (motor && motor->target_sink) { motor->target_sink(motor, (int)mode, target, 0.0f); return; }

    M3508_SetTargetDeferred(motor, mode, target);
    {
        can_frame_t frame;
        uint8_t index = (uint8_t)(motor->id - 1U);
        uint8_t group_offset = (motor->id <= 4U) ? 0U : 4U;
        uint8_t first_id = (motor->id <= 4U) ? 1U : 5U;

        m3508_command_current[index] = M3508_Calc(motor, 0.002f);
        M3508_BuildGroupFrame(first_id, &m3508_command_current[group_offset], &frame);
        frame.hfdcan = motor->hcan;
        (void)BspCan_Send(&frame);
    }
}

void M3508_Service(m3508_t *motor, float dt_s)
{
    can_frame_t frame;
    uint8_t index;
    uint8_t group_offset;
    uint8_t first_id;

    if (motor == NULL)
    {
        return;
    }
    index = (uint8_t)(motor->id - 1U);
    group_offset = (motor->id <= 4U) ? 0U : 4U;
    first_id = (motor->id <= 4U) ? 1U : 5U;
    m3508_command_current[index] = M3508_Calc(motor, dt_s);
    M3508_BuildGroupFrame(first_id, &m3508_command_current[group_offset], &frame);
    frame.hfdcan = motor->hcan;
    (void)BspCan_Send(&frame);
}

bool M3508_Stop(m3508_t *motor)
{
    if (motor == NULL)
    {
        return false;
    }

    M3508_BuildSpecial(motor, M3508_DISABLE);
    M3508_SetTarget(motor, M3508_MODE_STOP, 0.0f);
    return true;
}

void M3508_SetPairPositionDegrees(m3508_t motors[2],
                                  float degrees)
{
    M3508_SetTarget(&motors[0], M3508_MODE_POSITION, degrees);
    M3508_SetTarget(&motors[1], M3508_MODE_POSITION, degrees);
}

int16_t M3508_Calc(m3508_t *motor,
                   float dt_s)
{

    motor->position_pid.output_limit = m3508_trajectory_max_speed_rad_s;
    float target_speed;
    float current;
    float current_raw;


    if (motor->startup_zero_calibrating)
    {
        if (motor->zero_stable_frames >= M3508_ZERO_STABLE_FRAMES)
        {
            M3508_ResetSoftwareZero(motor);
            motor->startup_zero_calibrating = false;
            motor->startup_zero_complete = true;
            /* 回零完成后保持输出端 5 度，不能继续使用首次反馈时的 0 度目标。 */
            M3508_SetTargetDeferred(motor, M3508_MODE_POSITION, M3508_STARTUP_HOLD_DEG);
            return 0;
        }
        motor->mode = M3508_MODE_SPEED;
        motor->target_speed_rad_s = M3508_STARTUP_ZERO_SPEED_RAD_S;
        M3508_UpdateSpeedRamp(motor, dt_s);
        current = PID_Calc(&motor->speed_pid, motor->reference_speed_rad_s, motor->speed_rad_s, dt_s);
        goto m3508_output_current;
    }

    if (motor->mode == M3508_MODE_STOP)
    {
        return 0;
    }

    if (motor->mode == M3508_MODE_CURRENT)
    {
        current = motor->target_current_a;
    }
    else if (motor->mode == M3508_MODE_DAMPING)
    {
        motor->damping_pid.kd = motor->speed_pid.kd;
        motor->damping_pid.output_limit = motor->speed_pid.output_limit;
        current = PID_Calc(&motor->damping_pid, motor->target_speed_rad_s, motor->speed_rad_s, dt_s);
    }
    else if (motor->mode == M3508_MODE_SPEED)
    {
        M3508_UpdateSpeedRamp(motor, dt_s);
        current = PID_Calc(&motor->speed_pid, motor->reference_speed_rad_s, motor->speed_rad_s, dt_s);
    }
    else if (motor->mode == M3508_MODE_POSITION)
    {
        float speed_limit = m3508_trajectory_max_speed_rad_s;
        if (motor->trajectory_pending)
        {
            M3508_BeginPositionTrajectory(motor);
        }
        M3508_UpdatePositionTrajectory(motor, dt_s);
        target_speed = motor->reference_speed_rad_s +
                       PID_Calc(&motor->position_pid, motor->reference_position_rad, motor->position_rad, dt_s);
        target_speed = M3508_Clamp(target_speed, -speed_limit, speed_limit);
        current = PID_Calc(&motor->speed_pid, target_speed, motor->speed_rad_s, dt_s);
    }
    else   
    {
        return 0;
    }
    current = M3508_Clamp(current, -M3508_OUTPUT_CURRENT_LIMIT_A, M3508_OUTPUT_CURRENT_LIMIT_A);

m3508_output_current:
    current_raw = motor->direction * current / M3508_CURRENT_SCALE;

    if (current_raw > M3508_CURRENT_RAW_LIMIT)
    {
        current_raw = M3508_CURRENT_RAW_LIMIT;
    }
    else if (current_raw < -M3508_CURRENT_RAW_LIMIT)
    {
        current_raw = -M3508_CURRENT_RAW_LIMIT;
    }
    if (current_raw >= 0.0f)
    {
        return (int16_t)(current_raw + 0.5f);
    }
    return (int16_t)(current_raw - 0.5f);
}

void M3508_GetPositionDegrees(const m3508_t *motor, volatile float *position_degrees)
{
    if (position_degrees != NULL)
    {
        *position_degrees = (motor == NULL) ? 0.0f : motor->position_rad * 57.2957795131f;
    }
}

void M3508_BuildGroupFrame(uint8_t first_id,
                           const int16_t current[4],
                           can_frame_t *frame)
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

void M3508_BuildSpecial(m3508_t *motor, uint8_t command)
{
    if (motor == NULL)
    {
        return;
    }
    PID_Reset(&motor->position_pid);
    PID_Reset(&motor->speed_pid);
    PID_Reset(&motor->damping_pid);
    M3508_ResetMotion(motor);
    if (command == M3508_DISABLE)
    {
        motor->startup_hold_active = false;
        motor->mode = M3508_MODE_STOP;
        motor->target_current_a = 0.0f;
        motor->target_speed_rad_s = 0.0f;
        motor->target_position_rad = motor->position_rad;
    }
}

