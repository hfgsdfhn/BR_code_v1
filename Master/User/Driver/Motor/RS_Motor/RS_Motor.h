#ifndef RS_MOTOR_H
#define RS_MOTOR_H

#include "bsp_can.h"
#include "pid.h"
#include "trapezoid_planner.h"
#include <stdbool.h>
#include <stdint.h>

#define RS_ZERO_POSITION_TOLERANCE_RAD 0.01f

typedef enum
{
    RS_MODEL_00,
    RS_MODEL_01,
    RS_MODEL_05,
    RS_MODEL_COUNT
} rs_model_t;

typedef enum
{
    RS_MODE_STOP = 0U,
    RS_MODE_DAMPING,
    RS_MODE_SPEED,
    RS_MODE_POSITION,
    RS_MODE_MIT
} rs_mode_t;

typedef struct rs_config rs_config_t;

typedef struct
{
    void (*target_sink)(void *motor, int mode, float target, float position_deg);
    pid_t cascade_position_pid, cascade_speed_pid;
    uint32_t cascade_tick;
    float mit_kp, mit_kd, damping_kd;

    rs_model_t model;
    const rs_config_t *config; /* 初始化时绑定，多个同型号电机共用配置。 */
    FDCAN_HandleTypeDef *hcan;
    uint8_t id;
    int direction;
    rs_mode_t mode;
    float target;
    float hold_position;
    float reference_position;
    float reference_velocity;
    float trajectory_time_s;
    float accel_limit_rad_s2; /* 仅用于 RS05，零表示使用型号默认值。 */
    float trajectory_start_position;
    float trajectory_delta_position;
    float trajectory_k0;
    uint32_t trajectory_start_tick;
    uint32_t trajectory_duration_ms;
    volatile uint32_t last_feedback_tick;
    volatile uint32_t debug_feedback_age_ms;
    volatile uint32_t debug_feedback_count;
    volatile float position;
    volatile float single_position;
    volatile float velocity;
    volatile float torque;
    volatile float temperature_c;
    volatile uint8_t fault;
    volatile bool feedback_valid;
    volatile bool feedback_recovery_pending;
    volatile bool enabled;
    volatile uint8_t feedback_state;
    float continuous_position;
    bool continuous_valid;
    volatile bool offline_latched;
    volatile bool ever_feedback_received;
    volatile uint32_t reconnect_retry_tick;
    volatile uint32_t last_control_tick;
    bool trajectory_pending;
    bool trajectory_active;
    bool trajectory_bypass;
    volatile bool startup_hold_active;
    volatile bool recovery_trajectory;
    volatile uint8_t set_zero_position_request;
    bool zero_command_sent;
    volatile bool mechanical_zero_request;
    volatile uint32_t zero_retry_tick;
    volatile bool software_zero_calibrated;
    volatile float software_zero_position;
    trapezoid_t speed_planner;
    uint32_t speed_planner_tick;
    bool speed_planner_valid;
    float tau_ff_nm;
    uint8_t run_mode;
} rs_motor_t;

/* 按型号独立调节轨迹和速度模式的限制。 */
typedef struct
{
    float trajectory_max_speed_rad_s;
    float trajectory_max_acceleration_rad_s2;
    float speed_max_acceleration_rad_s2;
    float speed_limit_current_a;
    float speed_accel_rad_s2;
} rs_limits_t;

extern volatile rs_limits_t rs_limits[RS_MODEL_COUNT];
extern volatile float rs_recovery_max_speed_rad_s;
extern volatile float rs_recovery_max_acceleration_rad_s2;

HAL_StatusTypeDef RS_Init(rs_motor_t *motor, rs_model_t model, FDCAN_HandleTypeDef *hcan, uint8_t id, int direction);
bool RS_BuildSpecial(rs_motor_t *motor, uint8_t command);
bool RS_OnFrame(rs_motor_t *motor, const can_frame_t *frame);
void RS_SetTargetBasic(rs_motor_t *motor, rs_mode_t mode, float target);
void RS_SetTargetMIT(rs_motor_t *motor, rs_mode_t mode, float tau_nm, float output_degrees);
bool RS_Send(rs_motor_t *motor);
bool RS_Stop(rs_motor_t *motor);
void RS_Service(rs_motor_t *motor);
void RS_GetPositionDegrees(const rs_motor_t *motor, volatile float *position_degrees);

/* 各型号特有的标定接口。 */
void RS01_ResetSoftwareZero(rs_motor_t *motor);
void RS05_StartMechanicalZeroCalibration(rs_motor_t *motor);
bool RS05_IsMechanicalZeroCalibrationPending(const rs_motor_t *motor);
void RS05_CompleteMechanicalZeroCalibration(rs_motor_t *motor);
float RS05_RecoveryVelocity(float error_rad, float previous_rad_s, float actual_rad_s, float dt_s);

#endif
