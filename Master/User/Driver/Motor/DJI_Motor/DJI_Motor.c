#include "DJI_Motor.h"
#include "../motor_math.h"
#include "../motor_motion.h"
#include <string.h>

/* 输出轴默认限速取空载转速，轨迹加速度按负载惯量估算。 */
volatile float m2006_trajectory_max_speed_rad_s = 52.35987756f;
volatile float m2006_trajectory_max_acceleration_rad_s2 = 50.0f;
volatile float m3508_trajectory_max_speed_rad_s = 50.4757f;
volatile float m3508_trajectory_max_acceleration_rad_s2 = 251.328f;

typedef struct
{
    float kp, ki, kd, integral_limit, full, separation;
} dji_pid_config_t;

struct dji_config
{
    float reduction, scale, raw_limit, current_limit;
    volatile float *speed, *accel;
    float ramp, homing_speed, hold_degrees;
    uint8_t warmup_frames, stationary_frames;
    bool derivative_damping, live_limits;
    dji_pid_config_t position_pid, speed_pid;
};

static const dji_config_t config_2006 = {
    M2006_REDUCTION_RATIO, M2006_CURRENT_SCALE, M2006_CURRENT_RAW_LIMIT, M2006_SPEED_OUTPUT_LIMIT,
    &m2006_trajectory_max_speed_rad_s, &m2006_trajectory_max_acceleration_rad_s2,
    20.0f, M2006_STARTUP_ZERO_SPEED_RAD_S, M2006_STARTUP_HOLD_DEG,
    M2006_ZERO_STARTUP_STABLE_FRAMES, M2006_ZERO_STABLE_FRAMES, false, false,
    {M2006_POSITION_KP, M2006_POSITION_KI, M2006_POSITION_KD, M2006_POSITION_INTEGRAL_LIMIT,
     M2006_POSITION_I_FULL, M2006_POSITION_I_SEPARATION},
    {M2006_SPEED_KP, M2006_SPEED_KI, M2006_SPEED_KD, M2006_SPEED_INTEGRAL_LIMIT,
     M2006_SPEED_I_FULL, M2006_SPEED_I_SEPARATION}
};

static const dji_config_t config_3508 = {
    M3508_REDUCTION_RATIO, M3508_CURRENT_SCALE, M3508_CURRENT_RAW_LIMIT, M3508_OUTPUT_CURRENT_LIMIT_A,
    &m3508_trajectory_max_speed_rad_s, &m3508_trajectory_max_acceleration_rad_s2,
    0.0f, M3508_STARTUP_ZERO_SPEED_RAD_S, M3508_STARTUP_HOLD_DEG,
    0U, M3508_ZERO_STABLE_FRAMES, true, true,
    {M3508_POSITION_KP, M3508_POSITION_KI, M3508_POSITION_KD, M3508_POSITION_INTEGRAL_LIMIT,
     M3508_POSITION_I_FULL, M3508_POSITION_I_SEPARATION},
    {M3508_SPEED_KP, M3508_SPEED_KI, M3508_SPEED_KD, M3508_SPEED_INTEGRAL_LIMIT,
     M3508_SPEED_I_FULL, M3508_SPEED_I_SEPARATION}
};

/* 同一总线的两种型号共用组帧缓存，不同总线允许使用相同编号。 */
static int16_t *DJI_CommandsFor(FDCAN_HandleTypeDef *bus)
{
    static struct
    {
        FDCAN_HandleTypeDef *bus;
        int16_t current[DJI_MOTOR_COUNT];
    } groups[BSP_CAN_CHANNEL_COUNT];
    for (unsigned i = 0; i < BSP_CAN_CHANNEL_COUNT; ++i)
    {
        if (!groups[i].bus)
            groups[i].bus = bus;
        if (groups[i].bus == bus)
            return groups[i].current;
    }
    return NULL;
}

static bool DJI_HasTravelLimit(const dji_motor_t *motor)
{
    return motor->startup_zero_complete && motor->max_output_angle_deg > 0.0f;
}

float DJI_ClampPositionDegrees(const dji_motor_t *motor, float degrees)
{
    if (DJI_HasTravelLimit(motor))
        return Motor_Clamp(degrees, 0.0f, motor->max_output_angle_deg);
    return degrees;
}

static float DJI_ClampOutwardCommand(const dji_motor_t *motor, float command)
{
    if (DJI_HasTravelLimit(motor) &&
        ((motor->position_rad <= 0.0f && command < 0.0f) ||
         (motor->position_rad >= motor->max_output_angle_deg * DJI_DEG_TO_RAD && command > 0.0f)))
        return 0.0f;
    return command;
}

static float DJI_PositionTarget(dji_motor_t *motor, float target)
{
    /* 外部角度和传动比换算后的轴角度都要限幅。 */
    motor->target = DJI_ClampPositionDegrees(motor, target);
    float position = motor->target * DJI_DEG_TO_RAD * motor->output_ratio;
    return DJI_HasTravelLimit(motor) ? Motor_Clamp(position, 0.0f, motor->max_output_angle_deg * DJI_DEG_TO_RAD)
                                       : position;
}

static void DJI_UpdateCalibration(dji_motor_t *motor, bool stationary)
{
    /* 先等待启动反馈，速度环实际输出后才统计连续静止帧。 */
    if (motor->zero_phase == DJI_ZERO_WAITING)
    {
        if (++motor->zero_frames >= motor->config->warmup_frames)
        {
            motor->zero_phase = DJI_ZERO_READY;
            motor->zero_frames = 0U;
        }
    }
    else if (motor->zero_phase == DJI_ZERO_SEEKING)
    {
        if (!stationary)
            motor->zero_frames = 0U;
        else if (motor->zero_frames < motor->config->stationary_frames)
            ++motor->zero_frames;
    }
}

/* 根据相邻两帧的平均转速估算跨过的整圈数，避免丢帧时少算位移。 */
static int32_t DJI_ResolveEncoderDelta(const dji_motor_t *motor, float dt_s)
{
    int32_t delta = (int32_t)motor->encoder - motor->last_encoder;
    float expected = (motor->speed_rpm + motor->last_speed_rpm) * 0.5f * (DJI_ENCODER_COUNT / 60.0f) * dt_s;
    int32_t wraps = (int32_t)lroundf((expected - delta) / DJI_ENCODER_COUNT);
    if (wraps > DJI_ENCODER_MAX_WRAPS)
        wraps = DJI_ENCODER_MAX_WRAPS;
    else if (wraps < -DJI_ENCODER_MAX_WRAPS)
        wraps = -DJI_ENCODER_MAX_WRAPS;
    return delta + wraps * (int32_t)DJI_ENCODER_COUNT;
}

static void DJI_TimeBaseInit(void)
{
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0U;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
}

static void DJI_HoldPosition(dji_motor_t *motor, float position_rad)
{
    motor->reference_position_rad = position_rad;
    motor->reference_speed_rad_s = 0.0f;
    motor->reference_acceleration_rad_s2 = 0.0f;
}

static void DJI_ResetControl(dji_motor_t *motor)
{
    PID_Reset(&motor->position_pid);
    PID_Reset(&motor->speed_pid);
    PID_Reset(&motor->damping_pid);
    DJI_HoldPosition(motor, motor->position_rad);
    motor->trajectory_start_rad = motor->position_rad;
    motor->trajectory_delta_rad = 0.0f;
    motor->trajectory_duration_s = 0.0f;
    motor->trajectory_elapsed_s = 0.0f;
    motor->speed_reference_valid = false;
    motor->trajectory_pending = false;
    motor->trajectory_active = false;
}

bool DJI_IsSoftwareZeroCalibrated(const dji_motor_t *motor)
{
    return motor != NULL && motor->startup_zero_complete;
}

void DJI_ResetSoftwareZero(dji_motor_t *motor)
{
    if (motor == NULL || !motor->received)
        return;
    motor->zero_encoder = motor->total_encoder;
    motor->last_speed_rpm = motor->speed_rpm;
    motor->position_rad = 0.0f;
    motor->target_position_rad = 0.0f;
    DJI_ResetControl(motor);
}

void DJI_ResetFeedback(dji_motor_t *motor)
{
    if (motor == NULL)
        return;

    motor->feedback_online = false;
    motor->feedback_age_cycles = 0U;
    motor->zero_frames = 0U;
    motor->speed_rad_s = 0.0f;
    motor->current_raw = 0;
    DJI_ResetControl(motor);
}

static void DJI_UpdatePositionTrajectory(dji_motor_t *motor, float dt_s)
{
    if (motor->trajectory_pending)
    {
        quintic_plan_t plan;
        float distance = motor->target_position_rad - motor->position_rad;
        float limit = motor->speed_limit_rad_s;
        if (motor->recovery_trajectory)
            limit *= 0.3333333333f;
        Quintic_SetDefaultLimits(limit, motor->accel_limit_rad_s2, DJI_MIN_TRAJECTORY_S);
        Quintic_Plan(&plan, motor->position_rad, motor->target_position_rad, motor->speed_rad_s,
                     Quintic_DefaultDuration(distance, motor->speed_rad_s, motor->trajectory_time_s));
        motor->trajectory_start_rad = motor->position_rad;
        motor->trajectory_delta_rad = distance;
        motor->trajectory_k0 = plan.k0;
        motor->trajectory_duration_s = plan.duration;
        motor->trajectory_elapsed_s = 0.0f;
        motor->trajectory_pending = false;
        motor->trajectory_active = plan.duration > 0.0f;
    }
    if (!motor->trajectory_active || motor->trajectory_elapsed_s >= motor->trajectory_duration_s)
    {
        DJI_HoldPosition(motor, motor->target_position_rad);
        motor->trajectory_active = false;
        return;
    }

    Motor_Sample(motor->trajectory_start_rad, motor->trajectory_delta_rad, motor->trajectory_k0,
                 motor->trajectory_duration_s, motor->trajectory_elapsed_s, &motor->reference_position_rad,
                 &motor->reference_speed_rad_s, &motor->reference_acceleration_rad_s2);
    motor->trajectory_elapsed_s += dt_s;
}

static void DJI_UpdateSpeedRamp(dji_motor_t *motor, float dt_s)
{
    float delta;
    float step;
    float acceleration_limit = motor->speed_ramp_accel_rad_s2;
    if (acceleration_limit <= 0.0f)
        acceleration_limit = motor->config->ramp > 0.0f ? motor->config->ramp : motor->accel_limit_rad_s2;

    if (!motor->speed_reference_valid)
    {
        motor->reference_speed_rad_s = motor->speed_rad_s;
        motor->speed_reference_valid = true;
    }
    delta = motor->target_speed_rad_s - motor->reference_speed_rad_s;
    step = Motor_Clamp(delta, -acceleration_limit * dt_s, acceleration_limit * dt_s);
    motor->reference_speed_rad_s += step;
    motor->reference_acceleration_rad_s2 = step / dt_s;
    motor->trajectory_active =
        fabsf(motor->target_speed_rad_s - motor->reference_speed_rad_s) > DJI_TRAJECTORY_EPSILON;
}

bool DJI_OnFrame(dji_motor_t *motor,
                   const can_frame_t *frame)
{
    uint32_t now_cycle;
    float dt_s;
    bool first_feedback;
    bool reanchor;

    if (motor == NULL || !motor->config || frame == NULL || frame->hfdcan != motor->hcan ||
        frame->id_type != FDCAN_STANDARD_ID || frame->id != 0x200U + motor->id || frame->length != 8U)
        return false;

    first_feedback = !motor->received;
    motor->encoder = Motor_ReadBE16(&frame->data[0]);
    motor->speed_rpm = (int16_t)Motor_ReadBE16(&frame->data[2]);
    motor->current_raw = (int16_t)(motor->direction * (float)(int16_t)Motor_ReadBE16(&frame->data[4]));

    motor->temperature_c = frame->data[6];
    now_cycle = frame->rx_cycle != 0U ? frame->rx_cycle : DWT->CYCCNT;
    dt_s = first_feedback ? 0.0f : (float)(now_cycle - motor->last_frame_cycle) / (float)SystemCoreClock;
    motor->last_frame_cycle = now_cycle;
    reanchor = !first_feedback && (dt_s <= 0.0f || dt_s > DJI_ENCODER_MAX_FRAME_GAP_S);
    /* 首帧建立零点，断线恢复时只更新基准，不累加未知位移。 */
    if (first_feedback)
    {
        motor->total_encoder = 0;
        motor->zero_encoder = 0;
        motor->received = true;
    }
    else if (!reanchor)
    {
        int32_t difference = DJI_ResolveEncoderDelta(motor, dt_s);
        if (difference > 4096 || difference < -4096)
            ++motor->encoder_alias_events;
        motor->total_encoder += difference;
    }

    DJI_UpdateCalibration(motor, !first_feedback && !reanchor && motor->encoder == motor->last_encoder);
    motor->last_encoder = motor->encoder;
    motor->last_speed_rpm = motor->speed_rpm;
    motor->position_rad =
        motor->direction * (float)(motor->total_encoder - motor->zero_encoder) * TWO_PI / (DJI_ENCODER_COUNT * motor->config->reduction);
    motor->speed_rad_s = motor->direction * (float)motor->speed_rpm * RPM_TO_RAD_S / motor->config->reduction;

    if (first_feedback)
    {
        if (motor->hold_on_first_frame && !motor->startup_zero_calibrating)
        {
            motor->mode = DJI_MODE_POSITION;
            motor->target_position_rad = 0.0f;
            DJI_HoldPosition(motor, 0.0f);
            motor->trajectory_pending = false;
            motor->trajectory_active = false;
            motor->startup_hold_active = true;
        }
    }
    else if (reanchor)
    {
        if (motor->mode == DJI_MODE_POSITION)
        {
            motor->target_position_rad = motor->position_rad;
        }
        else if ((motor->mode == DJI_MODE_SPEED) || (motor->mode == DJI_MODE_DAMPING))
        {
            motor->target_speed_rad_s = 0.0f;
        }
        else if (motor->mode == DJI_MODE_CURRENT)
        {
            motor->target_current_a = 0.0f;
        }
        DJI_ResetControl(motor);
    }
    motor->feedback_online = true;
    motor->feedback_age_cycles = 0U;
    return true;
}

/* 停止清除未完成的回零，保留已经标定的零点，并禁止首帧自动恢复保持。 */
static void DJI_Disable(dji_motor_t *motor)
{
    motor->startup_zero_calibrating = false;
    motor->zero_phase = DJI_ZERO_IDLE;
    if (motor->commands)
        motor->commands[motor->id - 1U] = 0;
    motor->zero_frames = 0U;
    motor->hold_on_first_frame = false;
    motor->startup_hold_active = false;
    motor->mode = DJI_MODE_STOP;
    motor->target = 0.0f;
    motor->target_current_a = 0.0f;
    motor->target_speed_rad_s = 0.0f;
    motor->target_position_rad = motor->position_rad;
    DJI_ResetControl(motor);
}

void DJI_SetTargetDeferred(dji_motor_t *motor, dji_mode_t mode, float target)
{
    if (!motor)
        return;
    if (mode == DJI_MODE_STOP)
    {
        DJI_Disable(motor);
        return;
    }
    if (motor->startup_zero_calibrating)
        return;

    bool mode_changed = mode != motor->mode;
    if (mode_changed)
        DJI_ResetControl(motor);
    motor->mode = mode;
    if (mode == DJI_MODE_POSITION)
    {
        float position = DJI_PositionTarget(motor, target);
        if (mode_changed || fabsf(motor->target_position_rad - position) > DJI_TRAJECTORY_EPSILON)
        {
            motor->trajectory_pending = motor->trajectory_enabled;
            if (!motor->trajectory_pending)
            {
                DJI_HoldPosition(motor, position);
                motor->trajectory_active = false;
            }
        }
        motor->target_position_rad = position;
        motor->speed_reference_valid = false;
        return;
    }

    motor->target = target;
    motor->startup_hold_active = false;
    motor->trajectory_pending = false;
    if (mode != DJI_MODE_SPEED)
    {
        motor->trajectory_active = false;
        motor->speed_reference_valid = false;
    }
    if (mode == DJI_MODE_SPEED || mode == DJI_MODE_DAMPING)
        motor->target_speed_rad_s = target;
    else if (mode == DJI_MODE_CURRENT)
        motor->target_current_a = target;
    else
    {
        motor->target_current_a = 0.0f;
        motor->target_speed_rad_s = 0.0f;
    }
}

void DJI_SetTarget(dji_motor_t *motor, dji_mode_t mode, float target)
{
    if (motor == NULL)
        return;
    if (motor->target_sink)
    {
        if (mode == DJI_MODE_STOP)
            DJI_Disable(motor);
        motor->target_sink(motor, (int)mode, target, 0.0f);
        return;
    }
    DJI_SetTargetDeferred(motor, mode, target);
    DJI_Service(motor, DJI_TARGET_UPDATE_PERIOD_S);
}

void DJI_Service(dji_motor_t *motor, float dt_s)
{
    can_frame_t frame;
    if (!motor || !motor->commands)
        return;
    uint8_t offset = motor->id <= 4U ? 0U : 4U;
    motor->commands[motor->id - 1U] = DJI_Calc(motor, dt_s);
    DJI_BuildGroupFrame(offset + 1U, &motor->commands[offset], &frame);
    frame.hfdcan = motor->hcan;
    (void)BspCan_Send(&frame);
}

bool DJI_Stop(dji_motor_t *motor)
{
    if (motor == NULL)
        return false;

    DJI_SetTarget(motor, DJI_MODE_STOP, 0.0f);
    return true;
}

void DJI_GetPositionDegrees(const dji_motor_t *motor, volatile float *position_degrees)
{
    if (position_degrees != NULL)
    {
        *position_degrees = (motor == NULL) ? 0.0f : motor->position_rad * 57.2957795131f;
    }
}

void DJI_BuildGroupFrame(uint8_t first_id,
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

void DJI_BuildSpecial(dji_motor_t *motor, uint8_t command)
{
    if (!motor)
        return;
    if (command == DJI_DISABLE)
        DJI_Disable(motor);
    else
        DJI_ResetControl(motor);
}

static int16_t DJI_RawCurrent(const dji_motor_t *motor, float current)
{
    float raw = motor->direction * current / motor->config->scale;
    raw = Motor_Clamp(raw, -motor->config->raw_limit, motor->config->raw_limit);
    return (int16_t)(raw >= 0.0f ? raw + 0.5f : raw - 0.5f);
}

void DJI_StartSoftwareZeroCalibration(dji_motor_t *motor)
{
    if (!motor || !motor->config)
        return;
    DJI_Disable(motor);
    motor->startup_zero_calibrating = true;
    motor->startup_zero_complete = false;
    motor->zero_phase = motor->config->warmup_frames ? DJI_ZERO_WAITING : DJI_ZERO_READY;
    motor->target_speed_rad_s = motor->config->homing_speed;
}

static void DJI_InitPID(pid_t *pid, const dji_pid_config_t *cfg, float limit)
{
    PID_Init(pid, cfg->kp, cfg->ki, cfg->kd, limit, cfg->integral_limit);
    PID_SetIntegralSeparationRange(pid, cfg->full, cfg->separation);
}

static HAL_StatusTypeDef DJI_Init(dji_motor_t *motor, FDCAN_HandleTypeDef *bus, uint8_t id,
                                  int direction, const dji_config_t *cfg)
{
    if (!motor || !bus || !id || id > DJI_MOTOR_COUNT)
        return HAL_ERROR;
    int16_t *commands = DJI_CommandsFor(bus);
    if (!commands)
        return HAL_ERROR;
    memset(motor, 0, sizeof(*motor));
    DJI_TimeBaseInit();
    motor->config = cfg;
    motor->commands = commands;
    commands[id - 1U] = 0;
    motor->hcan = bus;
    motor->id = id;
    motor->direction = direction < 0 ? -1 : 1;
    motor->output_ratio = 1.0f;
    motor->hold_on_first_frame = true;
    motor->trajectory_enabled = true;
    motor->speed_limit_rad_s = *cfg->speed;
    motor->accel_limit_rad_s2 = *cfg->accel;
    motor->speed_ramp_accel_rad_s2 = cfg->ramp;
    DJI_InitPID(&motor->position_pid, &cfg->position_pid, motor->speed_limit_rad_s);
    DJI_InitPID(&motor->speed_pid, &cfg->speed_pid, cfg->raw_limit * cfg->scale);
    PID_Init(&motor->damping_pid, 0.0f, 0.0f, motor->speed_pid.kd, motor->speed_pid.output_limit, 0.0f);
    return HAL_OK;
}

HAL_StatusTypeDef M2006_Init(m2006_t *motor, FDCAN_HandleTypeDef *bus, uint8_t id, int direction)
{
    return DJI_Init(motor, bus, id, direction, &config_2006);
}

HAL_StatusTypeDef M3508_Init(m3508_t *motor, FDCAN_HandleTypeDef *bus, uint8_t id, int direction)
{
    return DJI_Init(motor, bus, id, direction, &config_3508);
}

void DJI_SetPairPositionDegrees(dji_motor_t motors[2], float degrees)
{
    DJI_SetPositionDegrees(&motors[0], degrees);
    DJI_SetPositionDegrees(&motors[1], degrees);
}

void DJI_SetPositionDegrees(dji_motor_t *motor,
                              float degrees)
{
    DJI_SetTarget(motor, DJI_MODE_POSITION, degrees);
}

int16_t DJI_Calc(dji_motor_t *motor,
                   float dt_s)
{
    if (!motor || !motor->config || !(dt_s > 0.0f))
        return 0;
    const dji_config_t *cfg = motor->config;
    /* 按型号选择实时全局限值或各轴独立限值。 */
    if (cfg->live_limits)
    {
        motor->speed_limit_rad_s = *cfg->speed;
        motor->accel_limit_rad_s2 = *cfg->accel;
    }
    motor->position_pid.output_limit = motor->speed_limit_rad_s;
    float target_speed;
    float current;

    if (motor->startup_zero_calibrating)
    {
        if (motor->zero_phase == DJI_ZERO_WAITING || !motor->feedback_online)
            return 0;

        if (motor->zero_phase == DJI_ZERO_READY)
            motor->zero_phase = DJI_ZERO_SEEKING;

        if (motor->zero_frames >= cfg->stationary_frames)
        {
            DJI_ResetSoftwareZero(motor);
            motor->startup_zero_calibrating = false;
            motor->zero_phase = DJI_ZERO_IDLE;
            motor->startup_zero_complete = true;
            DJI_SetTargetDeferred(motor, DJI_MODE_POSITION, cfg->hold_degrees);
            return 0;
        }
        motor->mode = DJI_MODE_SPEED;
        motor->target_speed_rad_s = cfg->homing_speed;
    }

    if (motor->mode == DJI_MODE_STOP)
        return 0;

    if (motor->mode == DJI_MODE_CURRENT)
    {
        current = motor->target_current_a;
    }
    else if (motor->mode == DJI_MODE_DAMPING && cfg->derivative_damping)
    {
        motor->damping_pid.kd = motor->speed_pid.kd;
        motor->damping_pid.output_limit = motor->speed_pid.output_limit;
        current = PID_Calc(&motor->damping_pid, motor->target_speed_rad_s, motor->speed_rad_s, dt_s);
    }
    else if (motor->mode == DJI_MODE_DAMPING)
    {
        target_speed = DJI_ClampOutwardCommand(motor, motor->target_speed_rad_s);
        current = Motor_Clamp(DJI_DAMPING_GAIN_A_PER_RAD_S * (target_speed - motor->speed_rad_s),
                              -DJI_DAMPING_CURRENT_LIMIT_A, DJI_DAMPING_CURRENT_LIMIT_A);
    }
    else if (motor->mode == DJI_MODE_SPEED)
    {
        DJI_UpdateSpeedRamp(motor, dt_s);
        if (!motor->startup_zero_calibrating)
            motor->reference_speed_rad_s = DJI_ClampOutwardCommand(motor, motor->reference_speed_rad_s);
        current = PID_Calc(&motor->speed_pid, motor->reference_speed_rad_s, motor->speed_rad_s, dt_s);
    }
    else if (motor->mode == DJI_MODE_POSITION)
    {
        float speed_limit = motor->speed_limit_rad_s;
        if (motor->trajectory_enabled)
            DJI_UpdatePositionTrajectory(motor, dt_s);
        else
            DJI_HoldPosition(motor, motor->target_position_rad);
        if (DJI_HasTravelLimit(motor))
        {
            float max_angle_rad = motor->max_output_angle_deg * DJI_DEG_TO_RAD;
            if ((motor->reference_position_rad <= 0.0f && motor->reference_speed_rad_s < 0.0f) ||
                (motor->reference_position_rad >= max_angle_rad && motor->reference_speed_rad_s > 0.0f))
                motor->reference_speed_rad_s = 0.0f;
            motor->reference_position_rad = Motor_Clamp(motor->reference_position_rad, 0.0f, max_angle_rad);
        }
        target_speed = motor->reference_speed_rad_s +
                       PID_Calc(&motor->position_pid, motor->reference_position_rad, motor->position_rad, dt_s);
        target_speed = Motor_Clamp(target_speed, -speed_limit, speed_limit);
        target_speed = DJI_ClampOutwardCommand(motor, target_speed);
        current = PID_Calc(&motor->speed_pid, target_speed, motor->speed_rad_s, dt_s);
    }
    else
        return 0;
    /* 回零期间允许向机械零点运动。 */
    if (!motor->startup_zero_calibrating)
    {
        float limited_current = DJI_ClampOutwardCommand(motor, current);
        if (limited_current != current)
            PID_Reset(&motor->speed_pid);
        current = Motor_Clamp(limited_current, -cfg->current_limit, cfg->current_limit);
    }
    return DJI_RawCurrent(motor, current);
}
