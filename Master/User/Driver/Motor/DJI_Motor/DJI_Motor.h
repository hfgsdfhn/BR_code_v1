#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H

#include "bsp_can.h"
#include "pid.h"
#include <stdbool.h>
#include <stdint.h>
#define DJI_TARGET_UPDATE_PERIOD_S 0.002f
#define DJI_DEG_TO_RAD 0.017453292519943295f
#define DJI_DISABLE 0U
#define DJI_MIN_TRAJECTORY_S 0.01f
#define DJI_TRAJECTORY_EPSILON 0.000001f
#define DJI_DAMPING_GAIN_A_PER_RAD_S 1.0f
#define DJI_DAMPING_CURRENT_LIMIT_A 2.0f
#define DJI_MOTOR_COUNT 8U
#define DJI_ENCODER_COUNT 8192.0f
/* 单帧最多允许多少个整圈（转速反馈异常时防止累加值被甩飞）。 */
#define DJI_ENCODER_MAX_WRAPS 10
/* 超过这个反馈间隔就不再按转速推算，交给断线重锚处理。 */
#define DJI_ENCODER_MAX_FRAME_GAP_S 0.05f
#define RPM_TO_RAD_S 0.10471975512f
#define TWO_PI 6.28318530718f

typedef enum
{
    DJI_MODE_STOP = 0U,
    DJI_MODE_DAMPING,
    DJI_MODE_SPEED,
    DJI_MODE_POSITION,
    DJI_MODE_CURRENT
} dji_mode_t;

typedef enum
{
    DJI_ZERO_IDLE,
    DJI_ZERO_WAITING,
    DJI_ZERO_READY,
    DJI_ZERO_SEEKING
} dji_zero_phase_t;

typedef struct dji_config dji_config_t;
typedef struct
{
    void (*target_sink)(void *motor, int mode, float target, float position_deg);

    const dji_config_t *config;
    int16_t *commands;
    FDCAN_HandleTypeDef *hcan;
    uint16_t feedback_age_cycles;
    uint8_t id;
    int direction;
    uint16_t encoder;
    uint16_t last_encoder;
    int32_t total_encoder; /* 首帧以来的累计编码器计数。 */
    int32_t zero_encoder;
    uint32_t last_frame_cycle;     /* 上一帧反馈的周期计数。 */
    uint32_t encoder_alias_events; /* 位移超过半圈的反馈帧数。 */
    float output_ratio;
    /* 本轴有效限幅（输出轴）。初始化时取全局默认，可由配置按轴覆盖。 */
    float speed_limit_rad_s;
    float accel_limit_rad_s2;
    float speed_ramp_accel_rad_s2; /* 速度模式斜坡加速度（输出轴 rad/s^2）。 */
    float max_output_angle_deg; /* 设为零时关闭校准后的行程限制。 */
    int16_t speed_rpm;
    int16_t last_speed_rpm;
    int16_t current_raw;
    uint8_t temperature_c;
    float position_rad;
    bool recovery_trajectory;
    float speed_rad_s;
    float target;
    float target_current_a;
    float target_position_rad;
    float target_speed_rad_s;
    float reference_position_rad;
    float reference_speed_rad_s;
    float reference_acceleration_rad_s2;
    float trajectory_time_s;
    bool trajectory_enabled;
    float trajectory_start_rad;
    float trajectory_delta_rad;
    float trajectory_k0;
    float trajectory_duration_s;
    float trajectory_elapsed_s;
    pid_t position_pid;
    pid_t speed_pid;
    pid_t damping_pid;
    dji_mode_t mode;
    dji_zero_phase_t zero_phase;
    uint8_t zero_frames;
    bool received;
    bool feedback_online;
    bool speed_reference_valid;
    bool trajectory_pending;
    bool trajectory_active;
    bool hold_on_first_frame;
    bool startup_hold_active;
    bool startup_zero_calibrating;
    bool startup_zero_complete;
} dji_motor_t;

bool DJI_OnFrame(dji_motor_t *motor, const can_frame_t *frame);
void DJI_SetTarget(dji_motor_t *motor, dji_mode_t mode, float target);
bool DJI_Stop(dji_motor_t *motor);
void DJI_SetPositionDegrees(dji_motor_t *motor, float degrees);
int16_t DJI_Calc(dji_motor_t *motor, float dt_s);
void DJI_BuildGroupFrame(uint8_t first_id, const int16_t current[4], can_frame_t *frame);
void DJI_ResetFeedback(dji_motor_t *motor);
void DJI_ResetSoftwareZero(dji_motor_t *motor);
void DJI_StartSoftwareZeroCalibration(dji_motor_t *motor);
bool DJI_IsSoftwareZeroCalibrated(const dji_motor_t *motor);
float DJI_ClampPositionDegrees(const dji_motor_t *motor, float degrees);
void DJI_Service(dji_motor_t *motor, float dt_s);
void DJI_GetPositionDegrees(const dji_motor_t *motor, volatile float *position_degrees);
void DJI_BuildSpecial(dji_motor_t *motor, uint8_t command);
void DJI_SetTargetDeferred(dji_motor_t *motor, dji_mode_t mode, float target);
void DJI_SetPairPositionDegrees(dji_motor_t motors[2], float degrees);

/* 2006 型号参数和原有调用接口。 */
typedef dji_motor_t m2006_t;
typedef dji_mode_t m2006_mode_t;
#define M2006_TARGET_UPDATE_PERIOD_S DJI_TARGET_UPDATE_PERIOD_S
#define M2006_DEG_TO_RAD DJI_DEG_TO_RAD
#define M2006_DISABLE DJI_DISABLE
#define M2006_MIN_TRAJECTORY_S DJI_MIN_TRAJECTORY_S
#define M2006_TRAJECTORY_EPSILON DJI_TRAJECTORY_EPSILON
#define M2006_DAMPING_GAIN_A_PER_RAD_S DJI_DAMPING_GAIN_A_PER_RAD_S
#define M2006_DAMPING_CURRENT_LIMIT_A DJI_DAMPING_CURRENT_LIMIT_A
#define M2006_MOTOR_COUNT DJI_MOTOR_COUNT
#define M2006_ENCODER_COUNT DJI_ENCODER_COUNT
#define M2006_REDUCTION_RATIO 36.0f
#define M2006_ENCODER_MAX_WRAPS DJI_ENCODER_MAX_WRAPS
#define M2006_ENCODER_MAX_FRAME_GAP_S DJI_ENCODER_MAX_FRAME_GAP_S
#define M2006_CURRENT_SCALE (10.0f / 10000.0f)
#define M2006_CURRENT_RAW_LIMIT 10000.0f
#define M2006_ZERO_STARTUP_STABLE_FRAMES 20U
#define M2006_ZERO_STABLE_FRAMES 50U
#define M2006_STARTUP_ZERO_SPEED_RAD_S (-10.0f)
#define M2006_STARTUP_HOLD_DEG (5.0f)
extern volatile float m2006_trajectory_max_speed_rad_s;
extern volatile float m2006_trajectory_max_acceleration_rad_s2;
HAL_StatusTypeDef M2006_Init(m2006_t *motor, FDCAN_HandleTypeDef *hcan, uint8_t id, int direction);
#define M2006_OnFrame DJI_OnFrame
#define M2006_SetTarget DJI_SetTarget
#define M2006_Stop DJI_Stop
#define M2006_SetPositionDegrees DJI_SetPositionDegrees
#define M2006_Calc DJI_Calc
#define M2006_BuildGroupFrame DJI_BuildGroupFrame
#define M2006_ResetFeedback DJI_ResetFeedback
#define M2006_ResetSoftwareZero DJI_ResetSoftwareZero
#define M2006_StartSoftwareZeroCalibration DJI_StartSoftwareZeroCalibration
#define M2006_IsSoftwareZeroCalibrated DJI_IsSoftwareZeroCalibrated
#define M2006_ClampPositionDegrees DJI_ClampPositionDegrees
#define M2006_Service DJI_Service
#define M2006_GetPositionDegrees DJI_GetPositionDegrees
#define M2006_BuildSpecial DJI_BuildSpecial
#define M2006_SetTargetDeferred DJI_SetTargetDeferred
#define M2006_POSITION_KP 94.247779608f
#define M2006_POSITION_KI 52.359877560f
#define M2006_POSITION_KD 0.523598776f
#define M2006_POSITION_INTEGRAL_LIMIT 0.002f
#define M2006_SPEED_KP 3.342253805f
#define M2006_SPEED_KI 2.387324146f
#define M2006_SPEED_KD 0.0f
#define M2006_SPEED_OUTPUT_LIMIT 10.0f
#define M2006_SPEED_INTEGRAL_LIMIT 0.052359878f
#define M2006_POSITION_I_FULL 0.01f
#define M2006_POSITION_I_SEPARATION 0.20f
#define M2006_SPEED_I_FULL 0.209440f
#define M2006_SPEED_I_SEPARATION 3.141593f
#define M2006_MODE_STOP DJI_MODE_STOP
#define M2006_MODE_DAMPING DJI_MODE_DAMPING
#define M2006_MODE_SPEED DJI_MODE_SPEED
#define M2006_MODE_POSITION DJI_MODE_POSITION
#define M2006_MODE_CURRENT DJI_MODE_CURRENT

/* 3508 型号参数和原有调用接口。 */
typedef dji_motor_t m3508_t;
typedef dji_mode_t m3508_mode_t;
#define M3508_DISABLE DJI_DISABLE
#define M3508_DEG_TO_RAD DJI_DEG_TO_RAD
#define M3508_MIN_TRAJECTORY_S DJI_MIN_TRAJECTORY_S
#define M3508_TRAJECTORY_EPSILON DJI_TRAJECTORY_EPSILON
#define M3508_MOTOR_COUNT DJI_MOTOR_COUNT
#define M3508_ENCODER_COUNT DJI_ENCODER_COUNT
#define M3508_REDUCTION_RATIO (3591.0f / 187.0f)
#define M3508_ENCODER_MAX_WRAPS DJI_ENCODER_MAX_WRAPS
#define M3508_ENCODER_MAX_FRAME_GAP_S DJI_ENCODER_MAX_FRAME_GAP_S
#define M3508_CURRENT_SCALE (20.0f / 16384.0f)
#define M3508_CURRENT_RAW_LIMIT 16384.0f
#define M3508_CUR_MAX_A 20.0f
#define M3508_OUTPUT_CURRENT_LIMIT_A 10.0f
#define M3508_ZERO_STABLE_FRAMES 20U
#define M3508_STARTUP_ZERO_SPEED_RAD_S (-10.0f)
#define M3508_STARTUP_HOLD_DEG 5.0f
extern volatile float m3508_trajectory_max_speed_rad_s;
extern volatile float m3508_trajectory_max_acceleration_rad_s2;
HAL_StatusTypeDef M3508_Init(m3508_t *motor, FDCAN_HandleTypeDef *hcan, uint8_t id, int direction);
#define M3508_OnFrame DJI_OnFrame
#define M3508_SetTarget DJI_SetTarget
#define M3508_Stop DJI_Stop
#define M3508_SetPairPositionDegrees DJI_SetPairPositionDegrees
#define M3508_Calc DJI_Calc
#define M3508_BuildGroupFrame DJI_BuildGroupFrame
#define M3508_ResetFeedback DJI_ResetFeedback
#define M3508_ResetSoftwareZero DJI_ResetSoftwareZero
#define M3508_StartSoftwareZeroCalibration DJI_StartSoftwareZeroCalibration
#define M3508_IsSoftwareZeroCalibrated DJI_IsSoftwareZeroCalibrated
#define M3508_Service DJI_Service
#define M3508_GetPositionDegrees DJI_GetPositionDegrees
#define M3508_BuildSpecial DJI_BuildSpecial
#define M3508_SetTargetDeferred DJI_SetTargetDeferred
#define M3508_POSITION_KP 20.4720f
#define M3508_POSITION_KI 0.0f
#define M3508_POSITION_KD 0.0f
#define M3508_POSITION_INTEGRAL_LIMIT 0.0f
#define M3508_SPEED_KP 2.3988f
#define M3508_SPEED_KI 0.9325f
#define M3508_SPEED_KD 0.0f
#define M3508_SPEED_OUTPUT_LIMIT M3508_CUR_MAX_A
#define M3508_SPEED_INTEGRAL_LIMIT 6.0f
#define M3508_POSITION_I_FULL 0.01f
#define M3508_POSITION_I_SEPARATION 0.25f
#define M3508_SPEED_I_FULL 0.314159f
#define M3508_SPEED_I_SEPARATION 4.712389f
#define M3508_MODE_STOP DJI_MODE_STOP
#define M3508_MODE_DAMPING DJI_MODE_DAMPING
#define M3508_MODE_SPEED DJI_MODE_SPEED
#define M3508_MODE_POSITION DJI_MODE_POSITION
#define M3508_MODE_CURRENT DJI_MODE_CURRENT

#endif
