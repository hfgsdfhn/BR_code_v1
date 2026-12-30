#include "j4310.h"

#include "../motor_motion.h"
#include "../motor_math.h"
#include <string.h>

volatile float j4310_trajectory_max_speed_rad_s = 20.9440f;
volatile float j4310_trajectory_max_acceleration_rad_s2 = 15.0f;

volatile float j4310_speed_max_acceleration_rad_s2 = 15.0f;

extern volatile uint8_t arm_enable;

static bool J4310_IsFaultState(uint8_t state)
{
    return (state == 0x02U) || (state == 0x03U) || (state == 0x05U) || (state == 0x07U) ||
           ((state >= 0x08U) && (state <= 0x0EU));
}

static void J4310_InitFrame(const j4310_t *motor, can_frame_t *frame)
{
    memset(frame, 0, sizeof(*frame));
    frame->id_type = FDCAN_STANDARD_ID;
    frame->hfdcan = motor->hcan;
    frame->id = motor->motor_id;
    if (motor->mode == J4310_MODE_SPEED)
        frame->id += J4310_SPEED_ID_OFFSET;
    frame->length = 8U;
}

static float J4310_UintToFloat(uint16_t value, float min, float max, uint8_t bits)
{
    return (float)value * (max - min) / (float)((1UL << bits) - 1UL) + min;
}

static uint16_t J4310_FloatToUint(float value, float min, float max, uint8_t bits)
{
    value = Motor_Clamp(value, min, max);
    return (uint16_t)((value - min) * (float)((1UL << bits) - 1UL) / (max - min));
}

static void J4310_BuildSpecial(const j4310_t *motor, uint8_t command, can_frame_t *frame)
{
    J4310_InitFrame(motor, frame);
    memset(frame->data, 0xFF, sizeof(frame->data));
    frame->data[7] = command;
}

static void J4310_SendSpecial(const j4310_t *motor, uint8_t command)
{
    can_frame_t frame;
    J4310_BuildSpecial(motor, command, &frame);
    (void)BspCan_Send(&frame);
}

static float J4310_CurrentPosition(const j4310_t *motor)
{
    return motor->feedback.received ? motor->feedback.position_rad : motor->reference_position_rad;
}

static void J4310_CancelTrajectory(j4310_t *motor)
{
    motor->trajectory_pending = false;
    motor->trajectory_active = false;
}

static void J4310_ApplyTarget(j4310_t *motor, float speed_rad_s)
{
    motor->reference_position_rad = motor->target_position_rad;
    motor->reference_speed_rad_s = speed_rad_s;
    J4310_CancelTrajectory(motor);
}

static void J4310_BeginPositionTrajectory(j4310_t *motor, uint32_t now)
{
    quintic_plan_t plan;
    float speed_limit = j4310_trajectory_max_speed_rad_s;
    float acceleration_limit = j4310_trajectory_max_acceleration_rad_s2;
    float v0 = motor->feedback.received ? motor->feedback.speed_rad_s : 0.0f;

    motor->trajectory_start_rad = J4310_CurrentPosition(motor);

    if (motor->recovery_trajectory)
    {
        speed_limit *= 0.3333333333f;
        acceleration_limit *= 0.3333333333f;
    }

    Quintic_SetDefaultLimits(speed_limit, acceleration_limit, (float)J4310_TRAJECTORY_PERIOD_MS * 0.001f);
    Quintic_Plan(&plan, motor->trajectory_start_rad, motor->target_position_rad, v0,
                 Quintic_DefaultDuration(motor->target_position_rad - motor->trajectory_start_rad,
                                         v0, motor->trajectory_time_s));
    motor->trajectory_k0 = plan.k0;
    motor->trajectory_started_at = now;
    motor->trajectory_duration_ms = Motor_DurationMs(plan.duration, J4310_TRAJECTORY_PERIOD_MS);
    motor->trajectory_pending = false;
    /* 零时长轨迹也在本周期直接到达目标。 */
    motor->trajectory_active = true;
}

static void J4310_ServicePositionTrajectory(j4310_t *motor, uint32_t now)
{
    uint32_t elapsed_ms;
    if (motor->trajectory_bypass)
    {
        J4310_ApplyTarget(motor, 0.0f);
        return;
    }
    if (motor->trajectory_pending)
        J4310_BeginPositionTrajectory(motor, now);
    if (!motor->trajectory_active)
        return;
    elapsed_ms = now - motor->trajectory_started_at;
    if (elapsed_ms >= motor->trajectory_duration_ms)
    {
        motor->reference_position_rad = motor->target_position_rad;
        motor->reference_speed_rad_s = motor->target_speed_rad_s;
        motor->trajectory_active = false;
        return;
    }

    Motor_Sample(motor->trajectory_start_rad, motor->target_position_rad - motor->trajectory_start_rad,
                 motor->trajectory_k0, motor->trajectory_duration_ms * 0.001f, elapsed_ms * 0.001f,
                 &motor->reference_position_rad, &motor->reference_speed_rad_s, NULL);
}

HAL_StatusTypeDef J4310_Init(j4310_t *motor, FDCAN_HandleTypeDef *hcan,
                             uint8_t motor_id, uint16_t master_id, int direction)
{
    if (motor == NULL || hcan == NULL || motor_id == 0U || master_id == 0U)
        return HAL_ERROR;
    memset(motor, 0, sizeof(*motor));
    motor->mit_kp = J4310_MIT_POSITION_KP;
    motor->mit_kd = J4310_MIT_VELOCITY_KD;
    motor->hcan = hcan;
    motor->motor_id = motor_id;
    motor->master_id = master_id;
    motor->direction = (direction < 0) ? -1 : 1;
    motor->mode = (arm_enable != 0U) ? J4310_MODE_MIT : J4310_MODE_DAMPING;
    motor->startup_hold_pending = true;
    J4310_SendSpecial(motor, J4310_ENABLE_COMMAND);
    return HAL_OK;
}

void J4310_SetMode(j4310_t *motor, j4310_mode_t mode)
{
    motor->mode = mode;
}

void J4310_SetTargetMode(j4310_t *motor, j4310_mode_t mode, float target,
                         float speed_rad_s, float kp, float kd, float torque_nm)
{
    (void)speed_rad_s;
    (void)kp;
    (void)kd;
    if (mode == J4310_MODE_MIT)
        J4310_SetTargetMIT(motor, mode, torque_nm, target);
    else
        J4310_SetTargetBasic(motor, mode, target);
}

bool J4310_Stop(j4310_t *motor)
{
    if (motor == NULL)
        return false;

    motor->mode = J4310_MODE_STOP;
    motor->target_position_rad = J4310_CurrentPosition(motor);
    motor->target_speed_rad_s = 0.0f;
    motor->kp = 0.0f;
    motor->kd = 0.0f;
    motor->target_torque_nm = 0.0f;
    J4310_ApplyTarget(motor, 0.0f);
    motor->recovery_trajectory = false;
    J4310_SendSpecial(motor, J4310_DISABLE_COMMAND);
    return true;
}

void J4310_GetPositionDegrees(const j4310_t *motor, volatile float *position_degrees)
{
    if (position_degrees != NULL)
    {
        *position_degrees = (motor == NULL) ? 0.0f : motor->feedback.position_rad * 57.2957795131f;
    }
}

void J4310_RequestEnable(j4310_t *motor)
{
    if (motor == NULL)
        return;

    motor->startup_hold_pending = true;
    motor->startup_enable_countdown = 0U;
    motor->feedback.received = false;
    motor->feedback.age_cycles = 0U;
}

void J4310_SetMitTarget(j4310_t *motor, float position_degrees, float speed_rad_s, float kp, float kd, float torque_nm)
{
    if (!motor)
        return;
    float position_rad = position_degrees * J4310_DEG_TO_RAD;
    bool position_changed = fabsf(motor->target_position_rad - position_rad) > J4310_TRAJECTORY_EPSILON_RAD;
    bool position_control_started = (motor->kp <= 0.0f) && (kp > 0.0f);

    motor->target_position_rad = position_rad;
    motor->target_speed_rad_s = speed_rad_s;
    motor->kp = kp;
    motor->kd = kd;
    motor->target_torque_nm = torque_nm;
    motor->startup_hold_active = (kp > 0.0f);
    motor->recovery_trajectory = false;
    if (position_control_started)
        J4310_RequestEnable(motor);
    if (kp <= 0.0f)
    {
        J4310_ApplyTarget(motor, speed_rad_s);
    }
    else if (position_changed || position_control_started)
    {
        motor->trajectory_pending = true;
    }
}

void J4310_SetPositionDegrees(j4310_t *motor, float degrees, float kp, float kd, float torque_nm)
{
    (void)kp;
    (void)kd;
    (void)torque_nm;
    J4310_SetTargetBasic(motor, J4310_MODE_POSITION, degrees);
}

static bool J4310_CanStartHold(const j4310_t *motor)
{
    return motor->startup_hold_pending && motor->feedback.state == J4310_STATE_ENABLED &&
           motor->mode != J4310_MODE_DAMPING;
}

static void J4310_StartHold(j4310_t *motor)
{
    motor->mode = J4310_MODE_MIT;
    motor->target_position_rad =
        motor->motor_id == J4310_UCUP_ID ? J4310_UCUP_STARTUP_POSITION_DEG * J4310_DEG_TO_RAD : 0.0f;
    motor->target_speed_rad_s = 0.0f;
    motor->trajectory_start_rad = motor->feedback.position_rad;
    motor->reference_position_rad = motor->feedback.position_rad;
    motor->reference_speed_rad_s = motor->feedback.speed_rad_s;
    motor->trajectory_pending = fabsf(motor->feedback.position_rad - motor->target_position_rad) > J4310_TRAJECTORY_EPSILON_RAD;
    motor->trajectory_active = false;
    motor->target_torque_nm = 0.0f;
    motor->startup_hold_active = true;
    motor->startup_hold_pending = false;
}

bool J4310_OnFrame(j4310_t *motor, const can_frame_t *frame)
{
    uint16_t position;
    uint16_t speed;
    uint16_t torque;
    float raw_position_rad;
    bool was_fault_active;

    if ((motor == NULL) || (frame == NULL) || (frame->hfdcan != motor->hcan) ||
        (frame->id_type != FDCAN_STANDARD_ID) || (frame->id != motor->master_id) || (frame->length != 8U) ||
        ((frame->data[0] & 0x0FU) != motor->motor_id))
        return false;

    position = Motor_ReadBE16(&frame->data[1]);
    speed = ((uint16_t)frame->data[3] << 4U) | (frame->data[4] >> 4U);
    torque = ((uint16_t)(frame->data[4] & 0x0FU) << 8U) | frame->data[5];
    was_fault_active = motor->fault_active;
    motor->feedback.state = frame->data[0] >> 4U;
    raw_position_rad = motor->direction * J4310_UintToFloat(position, -J4310_POSITION_MAX, J4310_POSITION_MAX, 16U);
    motor->feedback.position_rad = Motor_NormalizeAngle(raw_position_rad, J4310_TWO_PI); /* 每帧反馈均归一化到 -π~π 后使用 */
    motor->position_tracking_valid = true;
    motor->last_raw_position_rad = raw_position_rad;
    motor->feedback.speed_rad_s = J4310_UintToFloat(speed, -J4310_SPEED_MAX, J4310_SPEED_MAX, 12U);
    motor->feedback.torque_nm = J4310_UintToFloat(torque, -J4310_TORQUE_MAX, J4310_TORQUE_MAX, 12U);
    motor->feedback.mos_temperature = frame->data[6];
    motor->feedback.rotor_temperature = frame->data[7];
    motor->feedback.received = true;
    motor->feedback.age_cycles = 0U;
    motor->offline_latched = false;

    if (J4310_IsFaultState(motor->feedback.state))
    {
        if (!was_fault_active)
        {
            motor->fault_disable_sent = false;
        }
        motor->fault_active = true;
        motor->fault_recovery_pending = false;
        return true;
    }
    if (was_fault_active)
    {
        motor->fault_active = false;
        motor->fault_disable_sent = false;
        motor->fault_recovery_pending = true;
        motor->startup_enable_countdown = 0U;
        return true;
    }
    if (motor->fault_recovery_pending)
    {
        if (motor->feedback.state != J4310_STATE_ENABLED)
            return true;
        motor->fault_recovery_pending = false;
    }
    if (motor->feedback.state == 0U && !motor->startup_hold_pending)
        J4310_RequestEnable(motor);
    if (J4310_CanStartHold(motor))
    {
        J4310_StartHold(motor);
        motor->recovery_trajectory = false;
    }
    return true;
}

void J4310_BuildEnable(const j4310_t *motor, can_frame_t *frame)
{
    J4310_BuildSpecial(motor, J4310_ENABLE_COMMAND, frame);
}

void J4310_BuildDisable(const j4310_t *motor, can_frame_t *frame)
{
    J4310_BuildSpecial(motor, J4310_DISABLE_COMMAND, frame);
}

void J4310_BuildMit(const j4310_t *motor, float position_rad, float speed_rad_s,
                    float kp, float kd, float torque_nm, can_frame_t *frame)
{
    uint16_t position = J4310_FloatToUint(position_rad, -J4310_POSITION_MAX, J4310_POSITION_MAX, 16U);
    uint16_t speed = J4310_FloatToUint(speed_rad_s, -J4310_SPEED_MAX, J4310_SPEED_MAX, 12U);
    uint16_t kp_raw = J4310_FloatToUint(kp, 0.0f, J4310_KP_MAX, 12U);
    uint16_t kd_raw = J4310_FloatToUint(kd, 0.0f, J4310_KD_MAX, 12U);
    uint16_t torque = J4310_FloatToUint(torque_nm, -J4310_TORQUE_MAX, J4310_TORQUE_MAX, 12U);

    J4310_InitFrame(motor, frame);
    frame->data[0] = (uint8_t)(position >> 8U);
    frame->data[1] = (uint8_t)position;
    frame->data[2] = (uint8_t)(speed >> 4U);
    frame->data[3] = (uint8_t)((speed << 4U) | (kp_raw >> 8U));
    frame->data[4] = (uint8_t)kp_raw;
    frame->data[5] = (uint8_t)(kd_raw >> 4U);
    frame->data[6] = (uint8_t)((kd_raw << 4U) | (torque >> 8U));
    frame->data[7] = (uint8_t)torque;
}

static void J4310_BuildVelocity(j4310_t *motor, uint32_t now, can_frame_t *frame)
{
    float speed_rad_s = Motor_PlanSpeed(&motor->speed_planner, &motor->speed_planner_valid,
                                       &motor->speed_planner_tick, now, motor->feedback.speed_rad_s,
                                       motor->target_speed_rad_s, j4310_speed_max_acceleration_rad_s2,
                                       J4310_SPEED_PLANNER_RESEED_SEC, J4310_SPEED_PLANNER_MAX_DT_SEC);
    J4310_InitFrame(motor, frame);
    /* 控制器和电机均采用小端浮点格式。 */
    memcpy(frame->data, &speed_rad_s, sizeof(speed_rad_s));
}

static void J4310_ResetCascade(j4310_t *motor)
{
    PID_Reset(&motor->cascade_position_pid);
    PID_Reset(&motor->cascade_speed_pid);
}

static float J4310_PositionTorque(j4310_t *motor, uint32_t now)
{
    float dt = (now - motor->cascade_tick) * 0.001f;
    motor->cascade_tick = now;
    if (dt <= 0.0f || dt > 0.02f)
        dt = J4310_CASCADE_PERIOD_S;
    if (!motor->cascade_configured)
    {
        PID_Init(&motor->cascade_position_pid, J4310_POSITION_PID_KP, J4310_POSITION_PID_KI,
                 J4310_POSITION_PID_KD, J4310_POSITION_SPEED_LIMIT, J4310_POSITION_PID_I_LIMIT);
        PID_Init(&motor->cascade_speed_pid, J4310_SPEED_PID_KP, J4310_SPEED_PID_KI,
                 J4310_SPEED_PID_KD, J4310_TORQUE_LIMIT, J4310_SPEED_PID_I_LIMIT);
        motor->cascade_configured = true;
    }
    J4310_ServicePositionTrajectory(motor, now);
    float speed_ref = PID_Calc(&motor->cascade_position_pid, motor->reference_position_rad,
                               motor->feedback.position_rad, dt);
    return PID_Calc(&motor->cascade_speed_pid, speed_ref, motor->feedback.speed_rad_s, dt);
}

bool J4310_BuildControlFrame(j4310_t *motor, float additional_torque_nm, uint32_t now, can_frame_t *frame)
{
    if (!motor || !frame)
        return false;

    if (motor->set_zero_position_request != 0U)
    {
        if (motor->feedback.received &&
            fabsf(motor->last_raw_position_rad) <= J4310_ZERO_POSITION_TOLERANCE_RAD)
        {
            J4310_CancelTrajectory(motor);
            motor->set_zero_position_request = 0U;
            motor->zero_command_sent = false;
            return false;
        }
        J4310_BuildSpecial(motor, J4310_SET_ZERO, frame);
        motor->zero_command_sent = true;
        return true;
    }
    if (motor->fault_active)
    {
        if (motor->fault_disable_sent)
            return false;
        J4310_BuildDisable(motor, frame);
        motor->fault_disable_sent = true;
        return true;
    }

    if (motor->fault_recovery_pending || motor->startup_hold_pending)
    {
        if (motor->startup_enable_countdown > 0U)
        {
            motor->startup_enable_countdown--;
            return false;
        }

        J4310_BuildEnable(motor, frame);
        motor->startup_enable_countdown = J4310_STARTUP_ENABLE_RETRY_CYCLES - 1U;
        return true;
    }

    float kd = 0.0f;
    switch (motor->mode)
    {
    case J4310_MODE_SPEED:
        J4310_BuildVelocity(motor, now, frame);
        return true;
    case J4310_MODE_MIT:
        J4310_ServicePositionTrajectory(motor, now);
        J4310_BuildMit(motor, motor->direction * motor->reference_position_rad,
                       motor->direction * motor->reference_speed_rad_s, motor->mit_kp, motor->mit_kd,
                       motor->direction * motor->target_torque_nm, frame);
        return true;
    case J4310_MODE_STOP:
        additional_torque_nm = 0.0f;
        break;
    case J4310_MODE_DAMPING:
        kd = J4310_DAMPING_KD;
        break;
    case J4310_MODE_POSITION:
        additional_torque_nm += J4310_PositionTorque(motor, now);
        break;
    default:
        return false;
    }
    J4310_BuildMit(motor, motor->feedback.position_rad, 0.0f, 0.0f, kd, additional_torque_nm, frame);
    return true;
}

void J4310_SetTargetBasic(j4310_t *motor, j4310_mode_t mode, float target)
{
    if (!motor || !isfinite(target) || mode < J4310_MODE_STOP || mode >= J4310_MODE_MIT)
        return;
    if (motor->target_sink)
    {
        motor->target_sink(motor, mode, target, 0);
        return;
    }
    if (motor->mode != mode)
    {
        J4310_ResetCascade(motor);
        motor->cascade_tick = HAL_GetTick();
    }
    if (mode == J4310_MODE_POSITION)
    {
        float p = target * J4310_DEG_TO_RAD;
        if (fabsf(p) > J4310_POSITION_MAX)
            return;
        if (motor->mode != mode || fabsf(p - motor->target_position_rad) > J4310_TRAJECTORY_EPSILON_RAD)
            motor->trajectory_pending = true;
        motor->target_position_rad = p;
        motor->startup_hold_active = true;
    }
    else
    {
        motor->target_speed_rad_s = mode == J4310_MODE_SPEED ? target : 0;
        J4310_CancelTrajectory(motor);
        motor->startup_hold_active = false;
    }
    motor->target_torque_nm = 0;
    motor->mode = mode;
}

void J4310_SetTargetMIT(j4310_t *motor, j4310_mode_t mode, float tau_nm, float output_degrees)
{
    if (!motor || mode != J4310_MODE_MIT || !isfinite(tau_nm) || !isfinite(output_degrees))
        return;
    tau_nm = Motor_Clamp(tau_nm, -J4310_TORQUE_LIMIT, J4310_TORQUE_LIMIT);
    if (motor->target_sink)
    {
        motor->target_sink(motor, mode, tau_nm, output_degrees);
        return;
    }
    if (motor->motor_id == J4310_UCUP_ID && motor->startup_hold_pending)
        output_degrees = J4310_UCUP_STARTUP_POSITION_DEG;
    float position_target = output_degrees * J4310_DEG_TO_RAD;
    if (fabsf(position_target) > J4310_POSITION_MAX)
        return;
    bool mode_changed = motor->mode != J4310_MODE_MIT;
    if (mode_changed || fabsf(position_target - motor->target_position_rad) > J4310_TRAJECTORY_EPSILON_RAD)
    {
        motor->target_position_rad = position_target;
        motor->trajectory_pending = true;
        motor->trajectory_active = false;
    }
    motor->target_torque_nm = tau_nm;
    motor->mode = J4310_MODE_MIT;
    if (mode_changed)
    {
        motor->startup_hold_active = true;
        J4310_ResetCascade(motor);
    }
}

void J4310_Service(j4310_t *motor, float additional_torque_nm, uint32_t now)
{
    can_frame_t frame;
    if (motor == NULL)
        return;
    if (motor->feedback.received && motor->feedback.age_cycles < UINT16_MAX)
        motor->feedback.age_cycles++;
    if (motor->feedback.received && motor->feedback.age_cycles > J4310_FEEDBACK_TIMEOUT_CYCLES)
        J4310_RequestEnable(motor);
    if (motor->mode == J4310_MODE_DAMPING)
    {
        motor->startup_hold_pending = false;
        motor->startup_hold_active = false;
    }
    if (motor->feedback.received && motor->set_zero_position_request == 0U && J4310_CanStartHold(motor))
        J4310_StartHold(motor);

    bool disable_sent = motor->fault_disable_sent;
    uint8_t enable_countdown = motor->startup_enable_countdown;
    if (J4310_BuildControlFrame(motor, additional_torque_nm, now, &frame) && !BspCan_Send(&frame))
    {
        motor->fault_disable_sent = disable_sent;
        motor->startup_enable_countdown = enable_countdown;
    }
}
