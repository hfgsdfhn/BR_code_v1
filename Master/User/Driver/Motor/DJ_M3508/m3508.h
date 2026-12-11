
#ifndef M3508_H
#define M3508_H

#include "bsp_can.h"
#include "pid.h"
#include <stdbool.h>
#include <stdint.h>

#define M3508_ENABLE 1U
#define M3508_DISABLE 0U
#define M3508_DEG_TO_RAD 0.017453292519943295f
#define M3508_MIN_TRAJECTORY_S 0.01f
#define M3508_TRAJECTORY_EPSILON 0.000001f
#define M3508_FEEDBACK_TIMEOUT_CYCLES 250U
#define M3508_MOTOR_COUNT 8U
#define M3508_ENCODER_COUNT 8192.0f
#define M3508_REDUCTION_RATIO (3591.0f / 187.0f)
/* 单帧最多允许多少个整圈（转速反馈异常时防止累加值被甩飞）。 */
#define M3508_ENCODER_MAX_WRAPS 10
/* 超过这个反馈间隔就不再按转速推算，交给断线重锚处理。 */
#define M3508_ENCODER_MAX_FRAME_GAP_S 0.05f
#define M3508_CURRENT_SCALE (20.0f / 16384.0f)
#define M3508_CURRENT_RAW_LIMIT 16384.0f
#define M3508_CUR_MAX_A 20.0f
/* 实际输出电流上限（A）：发帧前对所有模式生效 */
#define M3508_OUTPUT_CURRENT_LIMIT_A 10.0f

#define M3508_ZERO_STABLE_FRAMES 20U
#define M3508_STARTUP_ZERO_SPEED_RAD_S (-10.0f)
#define M3508_STARTUP_HOLD_DEG      5.0f
#define M3508_ZERO_MAX_STEP_COUNTS 128
#define M3508_ZERO_MAX_SPEED_RPM 30
#define RPM_TO_RAD_S 0.10471975512f
#define TWO_PI 6.28318530718f

typedef enum
{
    M3508_MODE_STOP = 0U,
    M3508_MODE_DAMPING,
    M3508_MODE_SPEED,
    M3508_MODE_POSITION,
    M3508_MODE_CURRENT
} m3508_mode_t;

typedef struct
{
    void (*target_sink)(void *motor, int mode, float target,
                        float position_deg);

    FDCAN_HandleTypeDef *hcan;
    uint16_t feedback_age_cycles;
    uint8_t id;
    int direction;
    uint16_t encoder;
    uint16_t last_encoder;
    int32_t total_encoder; /* Cumulative count since first feedback. */
    int32_t zero_encoder;
    uint32_t last_frame_cycle;   /* DWT cycle counter of the previous feedback. */
    uint32_t encoder_alias_events; /* Frames whose delta spanned > half a turn. */
    int16_t speed_rpm;
    int16_t last_speed_rpm; /* Previous feedback speed for trapezoidal delta prediction. */
    int16_t current_raw;
    uint8_t temperature_c;
    float position_rad;
    bool recovery_trajectory;
    float speed_rad_s;
    float target_current_a;
    float target_position_rad;
    float target_speed_rad_s;
    float reference_position_rad;
    float reference_speed_rad_s;
    float reference_acceleration_rad_s2;
    float trajectory_time_s;
    float trajectory_start_rad;
    float trajectory_delta_rad;
    float trajectory_k0;
    float trajectory_duration_s;
    float trajectory_elapsed_s;
    pid_t position_pid;
    pid_t speed_pid;
    pid_t damping_pid;
    m3508_mode_t mode;
    uint8_t zero_stable_frames;
    bool received;
    bool feedback_online;
    bool speed_reference_valid;
    bool trajectory_pending;
    bool trajectory_active;
    bool startup_hold_active;
    bool startup_zero_calibrating;
    bool startup_zero_complete;
} m3508_t;

extern volatile float m3508_trajectory_max_speed_rad_s;
extern volatile float m3508_trajectory_max_acceleration_rad_s2;

HAL_StatusTypeDef M3508_Init(m3508_t *motor,
                             FDCAN_HandleTypeDef *hcan,
                             uint8_t id,
                             int direction);

bool M3508_OnFrame(m3508_t *motor,
                   const can_frame_t *frame);

void M3508_SetTarget(m3508_t *motor,
                     m3508_mode_t mode,
                     float target);

bool M3508_Stop(m3508_t *motor);

void M3508_SetPairPositionDegrees(m3508_t motors[2],
                                  float degrees);

int16_t M3508_Calc(m3508_t *motor,
                   float dt_s);

void M3508_BuildGroupFrame(uint8_t first_id,
                           const int16_t current[4],
                           can_frame_t *frame);

void M3508_ResetFeedback(m3508_t *motor);

void M3508_ResetSoftwareZero(m3508_t *motor);

void M3508_StartSoftwareZeroCalibration(m3508_t *motor);
bool M3508_IsSoftwareZeroCalibrated(const m3508_t *motor);

void M3508_Service(m3508_t *motor,
                   float dt_s);

void M3508_GetPositionDegrees(const m3508_t *motor,
                              volatile float *position_degrees);

#ifndef M3508_BUILD_SPECIAL_DECLARED
#define M3508_BUILD_SPECIAL_DECLARED

void M3508_BuildSpecial(m3508_t *motor, uint8_t command);
#endif

void M3508_SetTargetDeferred(m3508_t *motor, m3508_mode_t mode, float target);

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

#endif
