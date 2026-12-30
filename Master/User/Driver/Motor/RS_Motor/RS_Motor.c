#include "RS_Motor.h"
#include "../motor_math.h"
#include "../motor_motion.h"
#include <string.h>

extern volatile uint8_t arm_enable;

#define RS_SET_ZERO 6U
#define RS_ENABLE 3U
#define RS_DISABLE 4U
#define RS_CMD_MOTION 1U
#define RS_CMD_FEEDBACK 2U
#define RS_CMD_WRITE_PARAM 0x12U
#define RS_RUN_MODE_MIT 0U
#define RS_RUN_MODE_SPEED 2U
#define RS_IDX_RUN_MODE 0x7005U
#define RS_IDX_SPD_REF 0x700AU
#define RS_IDX_LIMIT_CUR 0x7018U
#define RS_IDX_ACC_RAD 0x7022U
#define RS_HOST_ID 0xFDU
#define RS_SPEED_PLANNER_RESEED_SEC 0.1f
#define RS_SPEED_PLANNER_MAX_DT_SEC 0.02f
#define RS_ANGLE_PERIOD 6.28318530718f
#define RS_DEG_TO_RAD 0.017453292519943295f
#define RS_POSITION_MIN (-12.57f)
#define RS_POSITION_MAX (12.57f)
#define RS_TRAJECTORY_PERIOD_MS (2U)
#define RS_TRAJECTORY_EPSILON_RAD (0.000001f)
#define RS_CASCADE_PERIOD_S 0.002f

typedef struct
{
    float kp, ki, kd, integral_limit;
} rs_pid_config_t;

typedef enum
{
    RS_ZERO_SOFTWARE,
    RS_ZERO_POLL,
    RS_ZERO_RETRY
} rs_zero_method_t;

struct rs_config
{
    float velocity_max, torque_max, position_speed_limit;
    float mit_kp, mit_kd, damping_kd;
    rs_pid_config_t position_pid, speed_pid;
    volatile rs_limits_t *limits;
    bool use_axis_direction;
    bool allow_axis_accel;
    rs_mode_t enabled_start_mode;
    rs_zero_method_t zero_method;
    uint16_t zero_poll_ms, zero_retry_ms;
    bool track_feedback_age;
    bool poll_when_idle; /* 停止和重连时主动查询反馈。 */
    bool retry_failed_enable; /* 使能发送失败时允许下个周期立即重试。 */
    uint8_t recovery_hold_id;
    float recovery_hold_deg;
};

/* 保留按型号在线调参的入口，各型号的电流和加速度限制相互独立。 */
volatile rs_limits_t rs_limits[RS_MODEL_COUNT] = {
    [RS_MODEL_01] = {
        .trajectory_max_speed_rad_s = 32.9867f,
        .trajectory_max_acceleration_rad_s2 = 30.0f,
        .speed_max_acceleration_rad_s2 = 30.0f,
        .speed_limit_current_a = 23.0f,
        .speed_accel_rad_s2 = 30.0f,
    },
    [RS_MODEL_00] = {
        .trajectory_max_speed_rad_s = 32.9867f,
        .trajectory_max_acceleration_rad_s2 = 30.0f,
        .speed_max_acceleration_rad_s2 = 30.0f,
        .speed_limit_current_a = 15.5f,
        .speed_accel_rad_s2 = 30.0f,
    },
    [RS_MODEL_05] = {
        .trajectory_max_speed_rad_s = 50.2655f,
        .trajectory_max_acceleration_rad_s2 = 30.0f,
        .speed_max_acceleration_rad_s2 = 30.0f,
        .speed_limit_current_a = 11.0f,
        .speed_accel_rad_s2 = 30.0f,
    },
};

/* 两组控制器参数依次为比例、积分、微分和积分限幅。 */
static const rs_config_t config_rs01 = {
    .velocity_max = 44.0f,
    .torque_max = 17.0f,
    .position_speed_limit = 32.9867f,
    .mit_kp = 20.0f, .mit_kd = 1.0f, .damping_kd = 2.0f,
    .position_pid = {4.0f, 0.0f, 0.0f, 0.0f},
    .speed_pid = {1.0f, 0.1f, 0.0f, 1.0f},
    .limits = &rs_limits[RS_MODEL_01],
    .zero_method = RS_ZERO_SOFTWARE,
    .poll_when_idle = true,
    .use_axis_direction = true,
    .allow_axis_accel = false,
    .enabled_start_mode = RS_MODE_DAMPING,
};

static const rs_config_t config_rs00 = {
    .velocity_max = 33.0f,
    .torque_max = 14.0f,
    .position_speed_limit = 32.9867f,
    .mit_kp = 20.0f, .mit_kd = 1.0f, .damping_kd = 2.0f,
    .position_pid = {4.0f, 0.0f, 0.0f, 0.0f},
    .speed_pid = {1.0f, 0.1f, 0.0f, 1.0f},
    .limits = &rs_limits[RS_MODEL_00],
    .zero_method = RS_ZERO_POLL, .zero_poll_ms = 5U,
    .track_feedback_age = true,
    .retry_failed_enable = true,
    .use_axis_direction = false,
    .allow_axis_accel = false,
    .enabled_start_mode = RS_MODE_MIT,
};

static const rs_config_t config_rs05 = {
    .velocity_max = 50.0f,
    .torque_max = 5.5f,
    .position_speed_limit = 50.2655f,
    .mit_kp = 20.0f, .mit_kd = 1.0f, .damping_kd = 2.0f,
    .position_pid = {4.0f, 0.0f, 0.0f, 0.0f},
    .speed_pid = {1.0f, 0.1f, 0.0f, 1.0f},
    .limits = &rs_limits[RS_MODEL_05],
    .zero_method = RS_ZERO_RETRY, .zero_retry_ms = 100U,
    .recovery_hold_id = 7U, .recovery_hold_deg = 5.0f,
    .use_axis_direction = false,
    .allow_axis_accel = true,
    .enabled_start_mode = RS_MODE_MIT,
};

static const rs_config_t *const rs_configs[RS_MODEL_COUNT] = {
    [RS_MODEL_01] = &config_rs01,
    [RS_MODEL_00] = &config_rs00,
    [RS_MODEL_05] = &config_rs05,
};

volatile float rs_recovery_max_speed_rad_s = 2.5f;
volatile float rs_recovery_max_acceleration_rad_s2 = 0.8333333333f;

/* 只有 RS01 的速度反馈、速度指令及串级控制力矩需要按安装方向换算。 */
static float RS_AxisDirection(const rs_motor_t *m)
{
    return m->config->use_axis_direction ? (float)m->direction : 1.0f;
}

static uint16_t RS_Encode(float v, float lo, float hi)
{
    v = Motor_Clamp(v, lo, hi);
    return (uint16_t)((v - lo) * 65535.0f / (hi - lo));
}

static float RS_Decode(uint16_t v, float lo, float hi)
{
    return lo + (float)v * (hi - lo) / 65535.0f;
}

static uint32_t RS_FrameId(uint8_t cmd, uint16_t extra, uint8_t id)
{
    return ((uint32_t)cmd << 24) | ((uint32_t)extra << 8) | id;
}

static void RS_BeginTrajectory(rs_motor_t *m, uint32_t now)
{
    quintic_plan_t plan;
    float start = m->position;
    float target = m->target;
    float speed = m->config->limits->trajectory_max_speed_rad_s;
    float accel = m->config->limits->trajectory_max_acceleration_rad_s2;
    if (m->config->allow_axis_accel && m->accel_limit_rad_s2 > 0.0f)
        accel = m->accel_limit_rad_s2;

    if (m->recovery_trajectory)
        speed *= 0.3333333333f;
    Quintic_SetDefaultLimits(speed, accel, (float)RS_TRAJECTORY_PERIOD_MS * 0.001f);
    Quintic_Plan(&plan, start, target, m->velocity,
                 Quintic_DefaultDuration(target - start, m->velocity, m->trajectory_time_s));
    m->trajectory_start_position = start;
    m->trajectory_delta_position = target - start;
    m->trajectory_k0 = plan.k0;
    m->trajectory_duration_ms = Motor_DurationMs(plan.duration, RS_TRAJECTORY_PERIOD_MS);
    m->trajectory_start_tick = now;
    m->trajectory_pending = false;
    m->trajectory_active = true;
}

static void RS_ServicePositionTrajectory(rs_motor_t *m, uint32_t now)
{
    uint32_t elapsed_ms;
    if (m->trajectory_bypass)
    {
        m->trajectory_pending = false;
        m->trajectory_active = false;
        m->reference_position = m->target;
        m->reference_velocity = 0.0f;
        return;
    }
    if (m->trajectory_pending)
        RS_BeginTrajectory(m, now);
    if (!m->trajectory_active)
        return;
    elapsed_ms = now - m->trajectory_start_tick;
    if (elapsed_ms >= m->trajectory_duration_ms)
    {
        m->reference_position = m->target;
        m->reference_velocity = 0.0f;
        m->trajectory_active = false;
        return;
    }
    Motor_Sample(m->trajectory_start_position, m->trajectory_delta_position, m->trajectory_k0,
                 m->trajectory_duration_ms * 0.001f, elapsed_ms * 0.001f,
                 &m->reference_position, &m->reference_velocity, NULL);
}

static bool RS_Transmit(FDCAN_HandleTypeDef *hcan, uint8_t cmd, uint16_t extra, uint8_t id, const uint8_t *data)
{
    can_frame_t frame = {0};
    if (data != NULL)
    {
        memcpy(frame.data, data, 8U);
    }
    frame.hfdcan = hcan;
    frame.id = RS_FrameId(cmd, extra, id);
    frame.id_type = FDCAN_EXTENDED_ID;
    frame.length = 8U;
    return BspCan_Send(&frame);
}

static bool RS_WriteParamFloat(rs_motor_t *m, uint16_t index, float value)
{
    uint8_t data[8] = {0};

    memcpy(&data[0], &index, 2U);
    memcpy(&data[4], &value, 4U);
    return RS_Transmit(m->hcan, RS_CMD_WRITE_PARAM, RS_HOST_ID, m->id, data);
}

static bool RS_EnsureMode(rs_motor_t *m, uint8_t mode)
{
    if (m->run_mode == mode)
        return true;
    uint16_t index = RS_IDX_RUN_MODE;
    uint8_t data[8] = {0};
    memcpy(data, &index, sizeof(index));
    data[4] = mode;
    if (!RS_Transmit(m->hcan, RS_CMD_WRITE_PARAM, RS_HOST_ID, m->id, data))
        return false;
    if (mode == RS_RUN_MODE_SPEED)
    {
        (void)RS_WriteParamFloat(m, RS_IDX_LIMIT_CUR, m->config->limits->speed_limit_current_a);
        (void)RS_WriteParamFloat(m, RS_IDX_ACC_RAD, m->config->limits->speed_accel_rad_s2);
    }
    m->run_mode = mode;
    return true;
}

static void RS_PutU16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value >> 8U);
    data[1] = (uint8_t)value;
}

static bool RS_Motion(rs_motor_t *m, float pos, float vel, float kp, float kd, float torque)
{
    const rs_config_t *cfg = m->config;
    uint8_t data[8];
    RS_PutU16(data, RS_Encode(pos, RS_POSITION_MIN, RS_POSITION_MAX));
    RS_PutU16(data + 2, RS_Encode(vel, -cfg->velocity_max, cfg->velocity_max));
    RS_PutU16(data + 4, RS_Encode(kp, 0.0f, 500.0f));
    RS_PutU16(data + 6, RS_Encode(kd, 0.0f, 5.0f));
    uint16_t torque_raw = RS_Encode(torque, -cfg->torque_max, cfg->torque_max);
    return RS_Transmit(m->hcan, RS_CMD_MOTION, torque_raw, m->id, data);
}

static bool RS_PollFeedback(rs_motor_t *m)
{
    return RS_Motion(m, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

static bool RS_SendSetZero(rs_motor_t *m)
{
    uint8_t data[8] = {1U};
    return RS_Transmit(m->hcan, RS_SET_ZERO, RS_HOST_ID, m->id, data);
}

static void RS_InitPID(pid_t *pid, const rs_pid_config_t *gains, float limit)
{
    PID_Init(pid, gains->kp, gains->ki, gains->kd, limit, gains->integral_limit);
}

static void RS_ResetCascade(rs_motor_t *m)
{
    PID_Reset(&m->cascade_position_pid);
    PID_Reset(&m->cascade_speed_pid);
}

HAL_StatusTypeDef RS_Init(rs_motor_t *m, rs_model_t model, FDCAN_HandleTypeDef *hcan, uint8_t id, int direction)
{
    if (!m || !hcan || id == 0U || (unsigned)model >= RS_MODEL_COUNT)
        return HAL_ERROR;
    memset(m, 0, sizeof(*m));
    const rs_config_t *cfg = rs_configs[model];
    m->config = cfg;
    RS_InitPID(&m->cascade_position_pid, &cfg->position_pid, cfg->position_speed_limit);
    RS_InitPID(&m->cascade_speed_pid, &cfg->speed_pid, cfg->torque_max);
    m->mit_kp = cfg->mit_kp;
    m->mit_kd = cfg->mit_kd;
    m->hcan = hcan;
    m->id = id;
    m->direction = direction < 0 ? -1 : 1;
    m->model = model;
    m->damping_kd = cfg->damping_kd;
    m->mode = arm_enable ? cfg->enabled_start_mode : RS_MODE_DAMPING;
    if (!cfg->retry_failed_enable)
        m->reconnect_retry_tick = HAL_GetTick() - 20U;
    (void)RS_BuildSpecial(m, RS_ENABLE);
    return HAL_OK;
}

bool RS_BuildSpecial(rs_motor_t *m, uint8_t command)
{
    if (m != NULL && command == RS_DISABLE)
    {
        m->startup_hold_active = false;
    }
    return (m != NULL) && (RS_Transmit(m->hcan, command, RS_HOST_ID, m->id, NULL));
}

bool RS_Stop(rs_motor_t *m)
{
    bool sent;

    if (!m)
        return false;
    m->startup_hold_active = false;
    m->mode = RS_MODE_STOP;
    m->reference_velocity = 0.0f;
    m->trajectory_pending = false;
    m->trajectory_active = false;
    m->recovery_trajectory = false;
    sent = RS_BuildSpecial(m, RS_DISABLE);
    m->enabled = false;
    return sent;
}

/* 位置控制和力矩前馈控制共用目标更新及轨迹重规划。 */
static void RS_ApplyTarget(rs_motor_t *m, rs_mode_t mode, float target, float torque)
{
    bool changed = m->mode != mode;
    if (changed)
    {
        RS_ResetCascade(m);
        if (mode != RS_MODE_MIT)
            m->cascade_tick = HAL_GetTick();
    }
    bool position = mode == RS_MODE_POSITION || mode == RS_MODE_MIT;
    bool replan = changed || fabsf(target - m->target) > RS_TRAJECTORY_EPSILON_RAD;
    if (!position || replan)
    {
        m->trajectory_pending = position;
        m->trajectory_active = false;
    }
    if (mode != RS_MODE_MIT || replan)
        m->target = target;
    if (mode != RS_MODE_MIT)
    {
        m->startup_hold_active = mode == RS_MODE_POSITION;
        m->recovery_trajectory = false;
    }
    else if (changed)
        m->startup_hold_active = true;
    m->tau_ff_nm = torque;
    m->mode = mode;
}

void RS_SetTargetBasic(rs_motor_t *m, rs_mode_t mode, float target)
{
    if (!m || !m->config || mode == RS_MODE_MIT)
        return;
    if (m->target_sink)
    {
        m->target_sink(m, (int)mode, target, 0.0f);
        return;
    }
    if (mode < RS_MODE_STOP || mode > RS_MODE_POSITION || !isfinite(target))
        return;
    if (mode == RS_MODE_POSITION)
        target = Motor_Clamp(target * RS_DEG_TO_RAD, RS_POSITION_MIN, RS_POSITION_MAX);
    else if (mode == RS_MODE_SPEED)
        target = Motor_Clamp(target, -m->config->velocity_max, m->config->velocity_max);
    else
        target = 0.0f;
    RS_ApplyTarget(m, mode, target, 0.0f);
}

void RS_SetTargetMIT(rs_motor_t *m, rs_mode_t mode, float tau_nm, float output_degrees)
{
    if (!m || !m->config || mode != RS_MODE_MIT || !isfinite(tau_nm) || !isfinite(output_degrees))
        return;
    float limit = m->config->torque_max;
    tau_nm = Motor_Clamp(tau_nm, -limit, limit);
    if (m->target_sink)
    {
        m->target_sink(m, (int)mode, tau_nm, output_degrees);
        return;
    }
    float position = output_degrees * RS_DEG_TO_RAD;
    if (fabsf(position) <= RS_POSITION_MAX)
        RS_ApplyTarget(m, mode, position, tau_nm);
}

static float RS_PlanSpeed(rs_motor_t *m, float target)
{
    return Motor_PlanSpeed(&m->speed_planner, &m->speed_planner_valid, &m->speed_planner_tick, HAL_GetTick(),
                           m->velocity, target, m->config->limits->speed_max_acceleration_rad_s2,
                           RS_SPEED_PLANNER_RESEED_SEC, RS_SPEED_PLANNER_MAX_DT_SEC);
}

bool RS_Send(rs_motor_t *m)
{
    float pos, vel = 0, tq = 0, kp = 0, kd = 0;
    uint32_t now;
    float dt;
    if (!m || !m->config)
        return false;
    if (m->mode == RS_MODE_STOP)
        return RS_Stop(m);
    if (m->mode == RS_MODE_SPEED)
    {
        if (!RS_EnsureMode(m, RS_RUN_MODE_SPEED))
            return false;
        return RS_WriteParamFloat(m, RS_IDX_SPD_REF, RS_AxisDirection(m) * RS_PlanSpeed(m, m->target));
    }
    if (!RS_EnsureMode(m, RS_RUN_MODE_MIT))
        return false;
    now = HAL_GetTick();
    dt = (now - m->cascade_tick) * 0.001f;
    m->cascade_tick = now;
    if (dt <= 0 || dt > 0.02f)
        dt = RS_CASCADE_PERIOD_S;
    pos = m->config->zero_method == RS_ZERO_SOFTWARE ? (float)m->direction * m->single_position : m->position;
    if (m->mode == RS_MODE_POSITION)
    {
        float speed_ref;
        RS_ServicePositionTrajectory(m, now);
        speed_ref = PID_Calc(&m->cascade_position_pid, m->reference_position, m->position, dt);
        tq = RS_AxisDirection(m) * (PID_Calc(&m->cascade_speed_pid, speed_ref, m->velocity, dt) + m->tau_ff_nm);
    }
    else if (m->mode == RS_MODE_DAMPING)
    {
        kd = m->damping_kd;
    }
    else if (m->mode == RS_MODE_MIT)
    {
        RS_ServicePositionTrajectory(m, now);
        pos = m->reference_position;
        if (m->config->zero_method == RS_ZERO_SOFTWARE)
        {
            if (!m->software_zero_calibrated)
                return false;
            pos += m->software_zero_position;
        }
        pos *= (float)m->direction;
        vel = (float)m->direction * m->reference_velocity;
        kp = m->mit_kp;
        kd = m->mit_kd;
        tq = (float)m->direction * m->tau_ff_nm;
    }
    else
        return false;
    return RS_Motion(m, pos, vel, kp, kd, tq);
}

bool RS_OnFrame(rs_motor_t *m, const can_frame_t *f)
{
    uint8_t cmd;
    bool recovering;

    if (!m || !m->config || !f || f->hfdcan != m->hcan || f->id_type != FDCAN_EXTENDED_ID || f->length != 8U)
        return false;

    cmd = (uint8_t)((f->id >> 24) & 0x1FU);

    if (cmd != RS_CMD_FEEDBACK || (uint8_t)f->id != RS_HOST_ID || (uint8_t)(f->id >> 8) != m->id)
        return false;

    const rs_config_t *cfg = m->config;
    m->fault = (uint8_t)((f->id >> 16) & 0x3FU);
    m->feedback_state = (uint8_t)((f->id >> 22) & 0x03U);
    m->enabled = (m->feedback_state == 2U) && (m->fault == 0U);

    m->single_position = (float)m->direction * RS_Decode(Motor_ReadBE16(&f->data[0]), RS_POSITION_MIN, RS_POSITION_MAX);
    m->velocity = RS_AxisDirection(m) * RS_Decode(Motor_ReadBE16(&f->data[2]), -cfg->velocity_max, cfg->velocity_max);
    m->torque = RS_Decode(Motor_ReadBE16(&f->data[4]), -cfg->torque_max, cfg->torque_max);
    m->temperature_c = (float)Motor_ReadBE16(&f->data[6]) * 0.1f;

    recovering = !m->feedback_valid;

    if (cfg->zero_method == RS_ZERO_SOFTWARE)
    {
        /* 首帧建立软件零点，断线重连时沿用最近一次标定。 */
        if (!m->software_zero_calibrated)
        {
            m->software_zero_position = m->single_position;
            m->software_zero_calibrated = true;
        }
        m->position = m->single_position - m->software_zero_position;
    }
    else
    {
        m->continuous_position = recovering ? Motor_NormalizeAngle(m->single_position, RS_ANGLE_PERIOD)
                                            : m->single_position;
        m->continuous_valid = true;
        m->position = m->single_position;
    }
    if (recovering)
    {
        m->hold_position = m->position;
        m->reference_position = m->position;
        m->reference_velocity = 0.0f;
        m->target = m->position;
        m->trajectory_pending = false;
        /* 上吸盘恢复反馈时回到五度保持位。 */
        if (cfg->recovery_hold_id && m->id == cfg->recovery_hold_id)
        {
            m->mode = RS_MODE_MIT;
            m->target = cfg->recovery_hold_deg * RS_DEG_TO_RAD;
            m->trajectory_pending = fabsf(m->position - m->target) > RS_TRAJECTORY_EPSILON_RAD;
        }
        m->trajectory_active = false;
        m->startup_hold_active = false;
        m->recovery_trajectory = false;
    }

    m->ever_feedback_received = true;
    m->feedback_valid = true;
    m->offline_latched = false;
    m->feedback_recovery_pending = false;
    m->last_feedback_tick = HAL_GetTick();
    if (cfg->track_feedback_age)
        m->debug_feedback_count++;
    return true;
}

void RS_GetPositionDegrees(const rs_motor_t *m, volatile float *position_degrees)
{
    if (position_degrees != NULL)
    {
        *position_degrees = (m == NULL) ? 0.0f : m->position * 57.2957795131f;
    }
}

void RS01_ResetSoftwareZero(rs_motor_t *m)
{
    if (!m || m->model != RS_MODEL_01 || !m->feedback_valid || (uint32_t)(HAL_GetTick() - m->last_feedback_tick) > 50U)
        return;

    /* 以当前反馈为新零点，清除旧坐标系下的目标和轨迹。 */
    m->software_zero_position = m->single_position;
    m->software_zero_calibrated = true;
    m->position = 0.0f;
    m->hold_position = 0.0f;
    m->target = 0.0f;
    m->reference_position = 0.0f;
    m->reference_velocity = 0.0f;
    m->trajectory_start_position = 0.0f;
    m->trajectory_delta_position = 0.0f;
    m->trajectory_pending = false;
    m->trajectory_active = false;
    m->recovery_trajectory = false;
    m->speed_planner_valid = false;
    m->tau_ff_nm = 0.0f;
    RS_ResetCascade(m);
}

float RS05_RecoveryVelocity(float error_rad, float previous_rad_s, float actual_rad_s, float dt_s)
{
    float speed = rs_recovery_max_speed_rad_s;
    float acceleration = rs_recovery_max_acceleration_rad_s2;
    float desired;
    float step;

    if (!isfinite(error_rad) || !isfinite(previous_rad_s) || !isfinite(actual_rad_s) || !isfinite(speed) ||
        !isfinite(acceleration) || speed <= 0.0f || acceleration <= 0.0f || !isfinite(dt_s))
        return 0.0f;

    if (fabsf(actual_rad_s) >= speed)
        return 0.0f;
    dt_s = Motor_Clamp(dt_s, 0.0f, 0.02f);
    desired = fminf(speed, sqrtf(2.0f * acceleration * fabsf(error_rad)));
    desired = fminf(desired, 4.0f * fabsf(error_rad));
    desired = copysignf(desired, error_rad);
    step = acceleration * dt_s;
    return Motor_Clamp(previous_rad_s + Motor_Clamp(desired - previous_rad_s, -step, step), -speed, speed);
}

void RS05_StartMechanicalZeroCalibration(rs_motor_t *motor)
{
    if (!motor || motor->model != RS_MODEL_05)
        return;
    motor->mechanical_zero_request = true;
    motor->zero_command_sent = false;
    motor->zero_retry_tick = 0U;
}

bool RS05_IsMechanicalZeroCalibrationPending(const rs_motor_t *motor)
{
    return motor && motor->model == RS_MODEL_05 && motor->mechanical_zero_request;
}

static void RS_CompleteZero(rs_motor_t *m)
{
    m->trajectory_pending = false;
    m->trajectory_active = false;
    m->zero_command_sent = false;
    if (m->config->zero_method == RS_ZERO_RETRY)
    {
        m->mechanical_zero_request = false;
        m->zero_retry_tick = 0U;
        RS_ResetCascade(m);
    }
    else
        m->set_zero_position_request = 0U;
}

void RS05_CompleteMechanicalZeroCalibration(rs_motor_t *m)
{
    if (m && m->config && m->model == RS_MODEL_05)
        RS_CompleteZero(m);
}

/* 两种机械置零共用指令、反馈判定和恢复使能，按配置选择轮询或重试。 */
static bool RS_ServiceZero(rs_motor_t *m, uint32_t now)
{
    const rs_config_t *cfg = m->config;
    bool retry = cfg->zero_method == RS_ZERO_RETRY;
    if (cfg->zero_method == RS_ZERO_SOFTWARE ||
        !(retry ? m->mechanical_zero_request : m->set_zero_position_request))
        return false;

    if (retry || now - m->last_control_tick >= cfg->zero_poll_ms)
    {
        if (!retry)
            m->last_control_tick = now;
        if (!m->zero_command_sent)
        {
            bool sent = RS_SendSetZero(m);
            m->zero_command_sent = sent || !retry;
            if (retry)
                return true;
        }
        else
            (void)RS_PollFeedback(m);
    }
    if (m->feedback_valid && fabsf(m->single_position) <= RS_ZERO_POSITION_TOLERANCE_RAD)
    {
        RS_CompleteZero(m);
        m->mode = RS_MODE_MIT;
        if (retry)
            m->reconnect_retry_tick = now;
        (void)RS_BuildSpecial(m, RS_ENABLE);
    }
    else if (retry && now - m->zero_retry_tick >= cfg->zero_retry_ms && RS_SendSetZero(m))
        m->zero_retry_tick = now;
    return true;
}

static void RS_Reconnect(rs_motor_t *m, uint32_t now)
{
    if (now - m->reconnect_retry_tick < 20U)
        return;
    bool poll = m->config->poll_when_idle;
    if (!poll || !m->enabled)
    {
        bool sent = RS_BuildSpecial(m, RS_ENABLE);
        if (!sent && m->config->retry_failed_enable)
            return;
    }
    m->reconnect_retry_tick = now;
    if (poll && RS_EnsureMode(m, RS_RUN_MODE_MIT))
        (void)RS_PollFeedback(m);
}

void RS_Service(rs_motor_t *m)
{
    uint32_t now;

    if (!m || !m->config)
        return;

    now = HAL_GetTick();
    uint32_t age = now - m->last_feedback_tick;
    if (m->config->track_feedback_age)
        m->debug_feedback_age_ms = age;

    if (age > 50U)
    {
        bool feedback_lost = m->feedback_valid;
        m->feedback_valid = false;
        m->offline_latched = true;
        m->feedback_recovery_pending = true;
        m->enabled = false;
        if (feedback_lost)
        {
            m->reconnect_retry_tick = now;
            (void)RS_BuildSpecial(m, RS_ENABLE);
        }
        m->fault = 0U;
        m->feedback_state = 0U;
    }

    if (RS_ServiceZero(m, now))
        return;
    if (!m->feedback_valid || !m->enabled || (m->config->zero_method == RS_ZERO_SOFTWARE && !m->software_zero_calibrated))
        RS_Reconnect(m, now);
    else if (now - m->last_control_tick >= 2U)
    {
        if (m->mode == RS_MODE_STOP && m->config->poll_when_idle)
        {
            m->last_control_tick = now;
            if (RS_EnsureMode(m, RS_RUN_MODE_MIT))
                (void)RS_PollFeedback(m);
        }
        else if (m->mode >= RS_MODE_DAMPING && m->mode <= RS_MODE_MIT)
        {
            m->last_control_tick = now;
            (void)RS_Send(m);
        }
    }
}
