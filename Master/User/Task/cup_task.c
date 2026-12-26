#include "cup_task.h"
#include "../Mechanism/Chassis/chassis.h"
#include "../Mechanism/Upper/cup_config.h"
#include "STP-23L.h"
#include "arm_task.h"
#include "bsp_uart.h"
#include "cmsis_os2.h"
#include "fdcan.h"
#include "my_main.h"
#include "status_task.h"
#include "upper.h"
#include "../Communication/xp_djboard.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

volatile float pd13_stp_normal_speed_rad_s = 25.0f; /* 与 f 对应的控制或状态参数 */
volatile float pd13_stp_decel_speed_rad_s = 20.0f; /* 与 f 对应的控制或状态参数 */
volatile float pd13_stp_decel_distance_cm = 8.0f; /* 与 f 对应的控制或状态参数 */
volatile float pd13_stp_upper_stop_distance_cm = 3.6f; /* 与 f 对应的控制或状态参数 */
volatile float pd13_stp_lower_stop_distance_cm = 2.6f; /* 与 f 对应的控制或状态参数 */

volatile uint8_t suction_enable = 1U; /* 吸盘机构总使能状态 */
volatile uint8_t j4310_ucup_control_parameter = 0U; /* 上层 J4310 吸盘控制参数选择 */
volatile uint8_t rs05_ucup_control_parameter = 0U; /* 上层 RS05 吸盘控制参数选择 */
volatile float suction_target[2][3] = {{10.0f, 5.0f, 0.0f}, {10.0f, 5.0f, 5.0f}}; /* 按执行器和关节索引存储的目标值 */
volatile uint32_t cup_command_epoch = 0U; /* 杯体控制命令版本计数 */
volatile uint8_t stp23l_state; /* 杯体机构执行器控制参数 */
bool stp23l_started[2]; /* 功能使能或流程状态标志 */
bool stp23l_done[2]; /* 功能使能或流程状态标志 */
static bool stp23l_drive_speed[2]; /* 执行器速度参数 */
#define STP23L_ENCODER_STALL_TIMEOUT_MS 500U
static int32_t stp23l_last_encoder[2];
static uint32_t stp23l_encoder_change_tick[2];
static bool stp23l_encoder_watch_valid[2];

static cup_action_t cup_act; /* 杯体机构执行器控制参数 */
volatile uint8_t cup_act_step; /* 杯体机构执行器控制参数 */
volatile bool cup_drive_allowed; /* 杯体机构驱动是否允许 */
static uint8_t pd13_press_step, pd14_press_step, pd15_press_step, pa8_press_step, k0_press_step; /* 与 k0_press_step 对应的控制或状态参数 */
static uint32_t pd10_release_tick; /* 动作定时基准或截止时间 */
static cup_reach_timer_t pd11_reach_timer; /* 执行器轨迹规划时间 */
static cup_reach_timer_t pd12_reach_timer; /* 执行器轨迹规划时间 */
static uint32_t pd11_delay_tick; /* 动作定时基准或截止时间 */
static uint32_t pd12_delay_tick; /* 动作定时基准或截止时间 */
static bool pa11_second_press_ready; /* 功能使能或流程状态标志 */
static bool pa12_second_press_ready; /* 功能使能或流程状态标志 */

volatile bool pd13_prepare_done; /* 功能使能或流程状态标志 */
volatile bool pd13_prepare_pending; /* 功能使能或流程状态标志 */
static bool pa8_home_pose_pending; /* 机械臂预设姿态关节角数组 */
static bool pa8_initial_home_pose_done; /* 机械臂预设姿态关节角数组 */
static bool pa8_dcup_delay_pending; /* 功能使能或流程状态标志 */
static uint32_t pa8_dcup_delay_tick; /* 动作定时基准或截止时间 */
static bool pd13_dcup_delay_pending; /* 功能使能或流程状态标志 */
static uint32_t pd13_dcup_delay_tick; /* 动作定时基准或截止时间 */
static void Cup_ServiceAction(void);
bool Cup_Reached(float ux, float dx, float uy, float dy);
static bool suction_position_hold; /* 夹持或吸盘控制状态 */
static bool suction_previous_pc3; /* 夹持或吸盘控制状态 */
static bool suction_previous_pc3_valid; /* 夹持或吸盘控制状态 */
static bool m3508_zero_complete_previous; /* 关节零点标定状态 */
static float suction_pc3_targets[2][3]; /* 按执行器和关节索引存储的目标值 */
static volatile uint8_t cup_remote_switch_state;

__ALIGNED(32) volatile float suction_feedback_angle[2][3];
volatile float stp23l_up_distance_cm; /* 杯体机构执行器控制参数 */
volatile float stp23l_down_distance_cm; /* 杯体机构执行器控制参数 */

static STP23L_Handle up_stp23l; /* 杯体机构执行器控制参数 */
static STP23L_Handle down_stp23l; /* 杯体机构执行器控制参数 */

volatile uint32_t cup_diag_stp_state; /* 杯体机构执行器控制参数 */
volatile uint32_t cup_diag_ucup_skip_offline; /* 对应执行器 PID 控制增益 */
volatile uint32_t cup_diag_ucup_skip_idle; /* 对应执行器 PID 控制增益 */
volatile uint32_t cup_diag_ucup_drive; /* 杯体机构执行器控制参数 */
volatile float    cup_diag_ucup_distance; /* 杯体机构执行器控制参数 */

void SuctionCup_Init(void)
{
    STP23L_Init(&up_stp23l);
    STP23L_Init(&down_stp23l);
    (void)BspUart_RegisterRxCallback(BSP_UART_UP_STP23L, UStp23lRx);
    (void)BspUart_RegisterRxCallback(BSP_UART_DOWN_STP23L, DStp23lRx);
}

static void SuctionCup_UpdateDistance(STP23L_Handle *handle, volatile float *distance_cm)
{
    uint16_t distance_mm;
    if (STP23L_GetAverageDistance(handle, 1U, &distance_mm) != 0U)
        *distance_cm = (float)distance_mm / 10.0f;
}

void UStp23lRx(const uint8_t *data, uint16_t size)
{
    if (STP23L_ParseBytes(&up_stp23l, data, size) != 0U)
        SuctionCup_UpdateDistance(&up_stp23l, &stp23l_up_distance_cm);
}

void DStp23lRx(const uint8_t *data, uint16_t size)
{
    if (STP23L_ParseBytes(&down_stp23l, data, size) != 0U)
        SuctionCup_UpdateDistance(&down_stp23l, &stp23l_down_distance_cm);
}

bool Cup_ServiceStp23lDistance(void)
{
    m2006_t *motors[2] = {&m2006_ucup[0], &m2006_dcup[0]}; /* 按上下杯机构索引映射的电机或距离对象 */
    const volatile float *distances[2] = {&stp23l_up_distance_cm, &stp23l_down_distance_cm}; /* 按上下杯机构索引映射的电机或距离对象 */
    unsigned side;

    cup_diag_stp_state = stp23l_state;

    if (stp23l_state == 3U)
        return true;

    if (stp23l_state != 2U)
    {
        stp23l_drive_speed[0] = false;
        stp23l_drive_speed[1] = false;
    }

    gpio_pd7 = 1U;
    gpio_pb6 = 1U;
    gpio_pb7 = 0U;
    gpio_pd4 = 0U;
    gpio_pd3 = 0U;
    suction_target[dcup][2U] = 0.0f;

    if (stp23l_state == 0U)
    {
        Cup_SetTarget(10.0f, 545.0f, 99.0f, 94.0f);
        stp23l_state = 1U;
    }
    else if (stp23l_state == 1U && Cup_AxisReached(dcup, 0U, 545.0f))
    {
        stp23l_state = 2U;
    }
    else if (stp23l_state == 2U)
    {
        for (side = 0U; side < 2U; ++side)
        {
            m2006_t *motor = motors[side]; /* 按上下杯机构索引映射的电机或距离对象 */
            float distance = *distances[side]; /* 按上下杯机构索引映射的电机或距离对象 */
            if (side == 0U)
                cup_diag_ucup_distance = distance;
            float stp23l_limit_deg = (side == 0U) ? BR_M2006_UPPER_CUP_STP23L_MAX_DEG
                                                  : BR_M2006_LOWER_CUP_STP23L_MAX_DEG;
            bool stp23l_has_limit = stp23l_limit_deg > 0.0f;
            if (!motor->feedback_online || !M2006_IsSoftwareZeroCalibrated(motor))
            {
                if (side == 0U)
                    cup_diag_ucup_skip_offline++;
                stp23l_drive_speed[side] = false;
                continue;
            }
            if (!stp23l_started[side] && distance > 0.0f && distance <= 25.0f)
                stp23l_started[side] = true;
            if (!stp23l_started[side] || stp23l_done[side])
            {
                if (side == 0U)
                    cup_diag_ucup_skip_idle++;
                stp23l_drive_speed[side] = false;
                continue;
            }
            if (distance <= (side == 0U ? pd13_stp_upper_stop_distance_cm : pd13_stp_lower_stop_distance_cm) ||
                (stp23l_has_limit && motor->position_rad >= stp23l_limit_deg * M2006_DEG_TO_RAD))
            {
                float hold_target = M2006_ClampPositionDegrees(motor, motor->position_rad * ARM_RAD_TO_DEG);
                M2006_SetTargetDeferred(motor, M2006_MODE_POSITION, hold_target);
                suction_target[side == 0U ? ucup : dcup][0U] = hold_target;
                stp23l_done[side] = true;
                stp23l_drive_speed[side] = false;
            }
            else
            {
                uint32_t now = HAL_GetTick();
                float speed = (distance <= pd13_stp_decel_distance_cm ||
                               (stp23l_has_limit &&
                                motor->position_rad >= (stp23l_limit_deg - pd13_stp_decel_distance_cm) * M2006_DEG_TO_RAD))
                                  ? pd13_stp_decel_speed_rad_s : pd13_stp_normal_speed_rad_s;
                if (!stp23l_encoder_watch_valid[side] || stp23l_last_encoder[side] != motor->total_encoder)
                {
                    stp23l_last_encoder[side] = motor->total_encoder;
                    stp23l_encoder_change_tick[side] = now;
                    stp23l_encoder_watch_valid[side] = true;
                }
                if ((uint32_t)(now - stp23l_encoder_change_tick[side]) >= STP23L_ENCODER_STALL_TIMEOUT_MS)
                {
                    float hold_target = M2006_ClampPositionDegrees(motor, motor->position_rad * ARM_RAD_TO_DEG);
                    M2006_SetTargetDeferred(motor, M2006_MODE_POSITION, hold_target);
                    suction_target[side == 0U ? ucup : dcup][0U] = hold_target;
                    stp23l_done[side] = true;
                    stp23l_drive_speed[side] = false;
                    continue;
                }
                M2006_SetTargetDeferred(motor, M2006_MODE_SPEED, speed);
                if (side == 0U)
                    cup_diag_ucup_drive++;
                stp23l_drive_speed[side] = true;
            }
        }
        if (stp23l_done[1])
            stp23l_state = 3U;
    }

    return stp23l_state == 3U;
}

void Cup_ResetAction(void)
{
    ++cup_command_epoch;
    cup_act = CUP_ACT_NONE;
    cup_act_step = 0U;
    pd11_reach_timer.started = 0U;
    pd12_reach_timer.started = 0U;
    pa11_second_press_ready = false;
    pa12_second_press_ready = false;
    pa8_dcup_delay_pending = false;
    pd13_dcup_delay_pending = false;
    pd13_prepare_pending = false;
    pd13_prepare_done = false;
    stp23l_state = 0U;
    stp23l_started[0] = false;
    stp23l_started[1] = false;
    stp23l_done[0] = false;
    stp23l_done[1] = false;
    stp23l_drive_speed[0] = false;
    stp23l_drive_speed[1] = false;
}

static bool SuctionCup_StartupZeroActive(void)
{
    return m2006_ucup[0].startup_zero_calibrating ||
           m2006_dcup[0].startup_zero_calibrating ||
           m2006_dcup[1].startup_zero_calibrating ||
           m3508_dcup[0].startup_zero_calibrating ||
           RS05_IsMechanicalZeroCalibrationPending(&rs05_ucup);
}

void SuctionCup_OnFrame(const can_frame_t *frame)
{
    unsigned i;
    if (frame == NULL)
        return;

    if (RS05_OnFrame(&rs05_ucup, frame))
    {
        suction_feedback_angle[ucup][1U] = rs05_ucup.position * ARM_RAD_TO_DEG;
        return;
    }

    if (J4310_OnFrame(&j4310_ucup, frame))
    {
        suction_feedback_angle[ucup][2U] = j4310_ucup.feedback.position_rad * ARM_RAD_TO_DEG;
        return;
    }

    if (M3508_OnFrame(&m3508_dcup[0], frame))
    {
        suction_feedback_angle[dcup][2U] = m3508_dcup[0].position_rad * ARM_RAD_TO_DEG;
        return;
    }

    if (M2006_OnFrame(&m2006_ucup[0], frame))
    {
        suction_feedback_angle[ucup][0U] = m2006_ucup[0].position_rad * ARM_RAD_TO_DEG;
        return;
    }
    for (i = 0U; i < 2U; ++i)
    {
        if (M2006_OnFrame(&m2006_dcup[i], frame))
        {
            suction_feedback_angle[dcup][i] = m2006_dcup[i].position_rad * ARM_RAD_TO_DEG;
            return;
        }
    }
}

static void SuctionCup_SendGroupFrames(void)
{
    can_frame_t frame;
    int16_t can2_current[4] = {0}; /* 按 CAN 通道和电机索引存储的电流数据 */
    int16_t can2_high_current[4] = {0}; /* 按 CAN 通道和电机索引存储的电流数据 */
    static uint32_t last_send_tick;
    uint32_t now = HAL_GetTick();
    float dt_s = M2006_TARGET_UPDATE_PERIOD_S;

    if (last_send_tick != 0U)
    {
        dt_s = (float)(uint32_t)(now - last_send_tick) * 0.001f;
        if (dt_s <= 0.0f)
            dt_s = M2006_TARGET_UPDATE_PERIOD_S;
        else if (dt_s > 0.02f)
            dt_s = 0.02f;
    }
    last_send_tick = now;

    if ((uint32_t)(now - upper_larm_command_tick) <= 50U)
        can2_current[0] = upper_larm_command_current;
    else
        can2_current[0] = 0;
    can2_current[1] = M2006_Calc(&m2006_dcup[0], dt_s);
    can2_current[2] = M2006_Calc(&m2006_dcup[1], dt_s);
    M2006_BuildGroupFrame(1U, can2_current, &frame);
    frame.hfdcan = &hfdcan2;
    (void)BspCan_Send(&frame);

    can2_high_current[0] = M3508_Calc(&m3508_dcup[0], 0.002f);
    M3508_BuildGroupFrame(5U, can2_high_current, &frame);
    frame.hfdcan = &hfdcan2;
    (void)BspCan_Send(&frame);

    J4310_Service(&j4310_ucup, 0.0f, HAL_GetTick());
    XpDjBoard_SendTargets((suction_enable != 0U) ? 1U : 0U);
}

static bool SuctionCup_TargetsChanged(void)
{
    unsigned side;
    unsigned axis;
    for (side = 0U; side < 2U; ++side)
    {
        for (axis = 0U; axis < 3U; ++axis)
        {
            if (suction_target[side][axis] != suction_pc3_targets[side][axis])
                return true;
        }
    }
    return false;
}

static bool SuctionCup_PositionControlAllowed(void)
{
    unsigned side;
    unsigned axis;

    if (!suction_previous_pc3_valid)
    {
        suction_previous_pc3 = pc3_low_mode;
        suction_previous_pc3_valid = true;
    }
    else if (pc3_low_mode != suction_previous_pc3)
    {
        if (!pc3_low_mode)
        {
            /* 自动切换到手动时用当前反馈同步目标，避免机构产生跳变。 */
            for (side = 0U; side < 2U; ++side)
            {
                for (axis = 0U; axis < 3U; ++axis)
                {
                    bool feedback_online =
                        (side == ucup && ((axis == 0U && m2006_ucup[0].feedback_online) ||
                                         (axis == 1U && rs05_ucup.feedback_valid))) ||
                        (side == dcup && ((axis < 2U && m2006_dcup[axis].feedback_online) ||
                                          (axis == 2U && m3508_dcup[0].feedback_online)));
                    if (feedback_online)
                        suction_target[side][axis] = suction_feedback_angle[side][axis];
                    suction_pc3_targets[side][axis] = suction_target[side][axis];
                }
            }
            suction_position_hold = false;
        }
        else
        {
            suction_position_hold = true;
            for (side = 0U; side < 2U; ++side)
            {
                for (axis = 0U; axis < 3U; ++axis)
                    suction_pc3_targets[side][axis] = suction_target[side][axis];
            }
        }
        suction_previous_pc3 = pc3_low_mode;
    }
    if (suction_position_hold && SuctionCup_TargetsChanged())
        suction_position_hold = false;
    return SuctionCup_StartupZeroActive() || !suction_position_hold;
}


bool Cup_ReachTimed(cup_reach_timer_t *timer, bool reached)
{
    uint32_t now;

    if (reached)
    {
        timer->started = 0U;
        return true;
    }

    now = HAL_GetTick();

    if ((timer->started == 0U) || (timer->epoch != cup_command_epoch))
    {
        timer->started = 1U;
        timer->epoch = cup_command_epoch;
        timer->start_tick = now;
    }

    if ((uint32_t)(now - timer->start_tick) >= CUP_REACH_TIMEOUT_MS)
    {
        timer->started = 0U;
        return true;
    }

    return false;
}

bool Cup_Reached(float ux, float dx, float uy, float dy)
{
    static cup_reach_timer_t timer;
    static float last_target[4]; /* 按执行器和关节索引存储的目标值 */
    static bool target_valid;

    if (!target_valid || last_target[0] != ux || last_target[1] != dx ||
        last_target[2] != uy || last_target[3] != dy)
    {
        last_target[0] = ux; last_target[1] = dx;
        last_target[2] = uy; last_target[3] = dy;
        target_valid = true;
        timer.started = 0U;
    }

    bool reached = fabsf(suction_feedback_angle[ucup][0U] - ux) <= CUP_REACH_TOLERANCE_DEG &&
                   fabsf(suction_feedback_angle[dcup][0U] - dx) <= CUP_REACH_TOLERANCE_DEG &&
                   fabsf(suction_feedback_angle[ucup][1U] - uy) <= CUP_REACH_TOLERANCE_DEG &&
                   fabsf(suction_feedback_angle[dcup][1U] - dy) <= CUP_REACH_TOLERANCE_DEG;

    return Cup_ReachTimed(&timer, reached);
}

bool Cup_AxisReached(unsigned side, unsigned axis, float target)
{
    static cup_reach_timer_t timers[2][3]; /* 到位判定使用的历史目标或计时器数组 */
    static float last_target[2][3]; /* 按执行器和关节索引存储的目标值 */
    static bool target_valid[2][3]; /* 按执行器和关节索引存储的目标值 */
    bool reached;

    if ((side >= 2U) || (axis >= 3U))
        return false;

    if (!target_valid[side][axis] || last_target[side][axis] != target)
    {
        last_target[side][axis] = target;
        target_valid[side][axis] = true;
        timers[side][axis].started = 0U;
    }

    reached = fabsf(suction_feedback_angle[side][axis] - target) <= CUP_REACH_TOLERANCE_DEG;

    return Cup_ReachTimed(&timers[side][axis], reached);
}

bool Cup_M3508Reached(float minimum, float maximum)
{
    static cup_reach_timer_t timer;
    static float last_minimum;
    static float last_maximum;
    static bool target_valid;

    if (!target_valid || last_minimum != minimum || last_maximum != maximum)
    {
        last_minimum = minimum;
        last_maximum = maximum;
        target_valid = true;
        timer.started = 0U;
    }

    bool reached = suction_feedback_angle[dcup][2U] >= minimum && /* 按执行器和关节索引存储的反馈角度 */
                   suction_feedback_angle[dcup][2U] <= maximum &&
                   (maximum - minimum) <= 20.0f;

    return Cup_ReachTimed(&timer, reached);
}

bool Cup_J4310Reached(float target)
{
    static cup_reach_timer_t timer;
    static float last_target;
    static bool target_valid;

    if (!target_valid || last_target != target)
    {
        last_target = target;
        target_valid = true;
        timer.started = 0U;
    }

    bool reached = fabsf(suction_feedback_angle[ucup][2U] - target) <= 5.0f;

    return Cup_ReachTimed(&timer,reached);
}

static void Cup_ToggleValveGroups(void)
{
    if ((gpio_pd7 == gpio_pb7) &&
        (gpio_pb6 == gpio_pd4) &&
        (gpio_pd7 == gpio_pb6))
    {
        gpio_pd7 = 1U;
        gpio_pb6 = 1U;
        gpio_pb7 = 0U;
        gpio_pd4 = 0U;
    }
    else
    {
        if (gpio_pd7 != gpio_pb7)
        {
            gpio_pd7 = (uint8_t)(gpio_pd7 == 0U ? 1U : 0U);
            gpio_pb7 = (uint8_t)(gpio_pb7 == 0U ? 1U : 0U);
        }
        if (gpio_pb6 != gpio_pd4)
        {
            gpio_pb6 = (uint8_t)(gpio_pb6 == 0U ? 1U : 0U);
            gpio_pd4 = (uint8_t)(gpio_pd4 == 0U ? 1U : 0U);
        }
    }
}

void Cup_SetTarget(float ux, float dx, float uy, float dy)
{
    suction_target[ucup][0U] = ux;
    suction_target[dcup][0U] = dx;
    suction_target[ucup][1U] = uy;
    suction_target[dcup][1U] = dy;

}

static void Cup_ServiceAction(void)
{

    if (pc3_low_mode ||
        ((cup_remote_switch_state & (1U << 0U)) == 0U) ||
        ((cup_remote_switch_state & (1U << 1U)) != 0U))
    {
        return;
    }

    if (cup_act == CUP_ACT_PD11)
    {
        if (cup_act_step == 0U && Cup_AxisReached(ucup, 2U, 0.0f))
        {
            gpio_pd3 = 0U;
            Cup_SetTarget(10.0f, 125.0f, 99.0f, 94.0f);
            cup_act_step = 1U;
        }
        return;
    }

    if (cup_act == CUP_ACT_PD13)
    {
        if (pd13_dcup_delay_pending &&
            (HAL_GetTick() - pd13_dcup_delay_tick) >= CUP_DCUP_SECOND_PRESS_DELAY_MS)
        {
            suction_target[dcup][2U] = 600.0f;
            pd13_dcup_delay_pending = false;
        }

        if (cup_act_step == 0U && Cup_AxisReached(ucup, 2U, 0.0f))
        {
            if (!pd13_prepare_done)
            {
                Cup_SetTarget(10.0f, 125.0f, 99.0f, 94.0f);
                pd13_prepare_pending = true;
            }
            cup_act_step = 1U;
        }
        else if (cup_act_step == 1U && pd13_prepare_pending)
        {
            if (Cup_Reached(10.0f, 125.0f, 99.0f, 94.0f))
            {
                pd13_prepare_pending = false;
                pd13_prepare_done = true;
            }
        }
        else if (cup_act_step == 1U && stp23l_state == 3U)
        {
            cup_act_step = 3U;
        }
        else if (cup_act_step == 2U && Cup_M3508Reached(820.0f, 840.0f))
        {
            stp23l_state = 0U;
            stp23l_started[0] = false;
            stp23l_started[1] = false;
            stp23l_done[0] = false;
            stp23l_done[1] = false;
            cup_act_step = 3U;
        }
        return;
    }

    if (cup_act == CUP_ACT_PD14)
    {
        if (cup_act_step == 0U && Cup_AxisReached(ucup, 2U, 0.0f))
        {
            Cup_SetTarget(330.0f, 830.0f, 189.0f, 184.0f);
            cup_act_step = 1U;
        }
        else if (cup_act_step == 2U && Cup_M3508Reached(0.0f, 10.0f))
            cup_act_step = 3U;
        else if (cup_act_step == 4U && (HAL_GetTick() - pd10_release_tick) >= 400U)
        {
            gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 0U; gpio_pd4 = 0U; cup_act_step = 5U;
        }
        else if (cup_act_step == 5U && (HAL_GetTick() - pd10_release_tick) >= 500U)
        {
            Cup_SetTarget(10.0f, 125.0f, 99.0f, 94.0f); cup_act = CUP_ACT_NONE; cup_act_step = 0U;
        }
        return;
    }

    if (cup_act == CUP_ACT_PD15)
    {
        if (cup_act_step == 0U && Cup_AxisReached(ucup, 2U, 0.0f))
        {
            Cup_SetTarget(330.0f, 830.0f, 9.0f, 4.0f); cup_act_step = 1U;
        }
        else if (cup_act_step == 2U && Cup_M3508Reached(0.0f, 10.0f))
            cup_act_step = 3U;
        else if (cup_act_step == 4U && (HAL_GetTick() - pd10_release_tick) >= 400U)
        {
            gpio_pd7 = 0U; gpio_pb6 = 0U; gpio_pb7 = 0U; gpio_pd4 = 0U; cup_act_step = 5U;
        }
        else if (cup_act_step == 5U && (HAL_GetTick() - pd10_release_tick) >= 500U)
        {
            Cup_SetTarget(10.0f, 125.0f, 99.0f, 94.0f); cup_act = CUP_ACT_NONE; cup_act_step = 0U;
        }
        return;
    }

    if (cup_act == CUP_ACT_PA8)
    {
        if (pa8_dcup_delay_pending &&
            (HAL_GetTick() - pa8_dcup_delay_tick) >= CUP_DCUP_SECOND_PRESS_DELAY_MS)
        {
            suction_target[dcup][2U] = 600.0f;
            pa8_dcup_delay_pending = false;
        }

        if (cup_act_step == 0U &&
            (!pa8_home_pose_pending || Cup_Reached(10.0f, 125.0f, 99.0f, 94.0f)))
        {
            pa8_home_pose_pending = false;
            Cup_SetTarget(435.0f, 780.0f, 99.0f, 94.0f);
            cup_act_step = 1U;
        }
        else if (cup_act_step == 2U && Cup_M3508Reached(820.0f, 840.0f))
        {

            Cup_SetTarget(10.0f, 125.0f, 99.0f, 94.0f);
            cup_act_step = 3U;
        }
        return;
    }

    if (cup_act == CUP_ACT_PA11)
    {
        if (pc3_low_mode)
        {
            Cup_ResetAction();
            return;
        }

        switch (cup_act_step)
        {
            case CUP_WAIT_INITIAL_125:
                if (Cup_Reached(610.0f, 125.0f, 99.0f, 94.0f))
                {
                    Cup_SetTarget(610.0f, 780.0f, 99.0f, 94.0f);
                    cup_act_step = CUP_WAIT_780;
                }
                break;
            case CUP_WAIT_780:
                if (Cup_Reached(610.0f, 780.0f, 99.0f, 94.0f))
                {
                    suction_target[dcup][2U] = 200.0f;
                    cup_act_step = CUP_WAIT_DCUP_200;
                }
                break;
            case CUP_WAIT_DCUP_200:
                if (Cup_ReachTimed(&pd11_reach_timer, fabsf(suction_feedback_angle[dcup][2U] - 200.0f) <= CUP_REACH_TOLERANCE_DEG))
                {
                    Cup_SetTarget(610.0f, 50.0f, 99.0f, 94.0f);
                    gpio_pd7 = 1U;
                    cup_act_step = CUP_WAIT_50;
                }
                break;
            case CUP_WAIT_50:
                if (Cup_Reached(610.0f, 50.0f, 99.0f, 94.0f))
                {
                    suction_target[dcup][2U] = 360.0f;
                    cup_act_step = CUP_WAIT_DCUP_360;
                }
                break;
            case CUP_WAIT_DCUP_360:
                if (Cup_ReachTimed(&pd11_reach_timer, fabsf(suction_feedback_angle[dcup][2U] - 360.0f) <= CUP_REACH_TOLERANCE_DEG))
                {
                    pd11_delay_tick = HAL_GetTick();
                    cup_act_step = CUP_WAIT_BEFORE_RELEASE;
                }
                break;
            case CUP_WAIT_BEFORE_RELEASE:
                if ((HAL_GetTick() - pd11_delay_tick) >= 500U)
                {
                    gpio_pb6 = 0U;
                    gpio_pd4 = 1U;
                    suction_target[ucup][2U] = 0.0f;
                    pd11_delay_tick = HAL_GetTick();
                    cup_act_step = CUP_WAIT_AFTER_RELEASE;
                }
                break;
            case CUP_WAIT_AFTER_RELEASE:
                if ((HAL_GetTick() - pd11_delay_tick) >= 500U)
                {
                    gpio_pd4 = 0U;
                    suction_target[dcup][2U] = 5.0f;
                    Cup_SetTarget(330.0f, 125.0f, 9.0f, 4.0f);
                    pa11_second_press_ready = true;
                    cup_act_step = CUP_WAIT_SECOND_PRESS;
                }
                break;
            case CUP_WAIT_PA12_FINAL:
                if (Cup_Reached(10.0f, 125.0f, 99.0f, 94.0f))
                {
                    gpio_pd3 = 0U;
                    pa12_second_press_ready = true;
                    cup_act_step = CUP_WAIT_SECOND_PRESS;
                }
                break;
            case CUP_WAIT_SECOND_PD7:
                if ((HAL_GetTick() - pd11_delay_tick) >= 500U)
                {
                    gpio_pd7 = 0U;
                    gpio_pb7 = 1U;
                    pd11_delay_tick = HAL_GetTick();
                    cup_act_step = CUP_WAIT_SECOND_PB7;
                }
                break;
            case CUP_WAIT_SECOND_PA11_PD7:
                if ((HAL_GetTick() - pd11_delay_tick) >= 700U)
                {
                    gpio_pd7 = 0U;
                    gpio_pb7 = 1U;
                    pd11_delay_tick = HAL_GetTick();
                    cup_act_step = CUP_WAIT_SECOND_PB7;
                }
                break;
            case CUP_WAIT_SECOND_PB7:
                if ((HAL_GetTick() - pd11_delay_tick) >= 100U)
                {
                    gpio_pb7 = 0U;
                    Cup_ResetAction();
                }
                break;
            default:
                break;
        }
    }

    if (cup_act == CUP_ACT_PA12)
    {
        if (pc3_low_mode)
        {
            Cup_ResetAction();
            return;
        }

        switch (cup_act_step)
        {
            case CUP_WAIT_INITIAL_125:
                if (Cup_Reached(610.0f, 125.0f, 99.0f, 94.0f))
                {
                    Cup_SetTarget(610.0f, 780.0f, 99.0f, 94.0f);
                    cup_act_step = CUP_WAIT_780;
                }
                break;
            case CUP_WAIT_780:
                if (Cup_Reached(610.0f, 780.0f, 99.0f, 94.0f))
                {
                    suction_target[dcup][2U] = 200.0f;
                    cup_act_step = CUP_WAIT_DCUP_200;
                }
                break;
            case CUP_WAIT_DCUP_200:
                if (Cup_ReachTimed(&pd12_reach_timer, fabsf(suction_feedback_angle[dcup][2U] - 200.0f) <= CUP_REACH_TOLERANCE_DEG))
                {
                    Cup_SetTarget(610.0f, 50.0f, 99.0f, 94.0f);
                    gpio_pd7 = 1U;
                    cup_act_step = CUP_WAIT_50;
                }
                break;
            case CUP_WAIT_50:
                if (Cup_Reached(610.0f, 50.0f, 99.0f, 94.0f))
                {
                    suction_target[dcup][2U] = 360.0f;
                    cup_act_step = CUP_WAIT_DCUP_360;
                }
                break;
            case CUP_WAIT_DCUP_360:
                if (Cup_ReachTimed(&pd12_reach_timer, fabsf(suction_feedback_angle[dcup][2U] - 360.0f) <= CUP_REACH_TOLERANCE_DEG))
                {
                    pd12_delay_tick = HAL_GetTick();
                    cup_act_step = CUP_WAIT_BEFORE_RELEASE;
                }
                break;
            case CUP_WAIT_BEFORE_RELEASE:
                if ((HAL_GetTick() - pd12_delay_tick) >= 500U)
                {
                    gpio_pb6 = 0U;
                    gpio_pd4 = 1U;
                    suction_target[ucup][2U] = 0.0f;
                    pd12_delay_tick = HAL_GetTick();
                    cup_act_step = CUP_WAIT_AFTER_RELEASE;
                }
                break;
            case CUP_WAIT_AFTER_RELEASE:
                if ((HAL_GetTick() - pd12_delay_tick) >= 500U)
                {
                    gpio_pd4 = 0U;
                    suction_target[dcup][2U] = 5.0f;
                    Cup_SetTarget(10.0f, 125.0f, 99.0f, 94.0f);
                    cup_act_step = CUP_WAIT_PA12_FINAL;
                }
                break;
            case CUP_WAIT_PA12_FINAL:
                if (Cup_Reached(10.0f, 125.0f, 99.0f, 94.0f))
                {
                    gpio_pd3 = 0U;
                    pa12_second_press_ready = true;
                    cup_act_step = CUP_WAIT_SECOND_PRESS;
                }
                break;
            case CUP_WAIT_SECOND_PD7:
                if ((HAL_GetTick() - pd12_delay_tick) >= 500U)
                {
                    gpio_pd7 = 0U;
                    gpio_pb7 = 1U;
                    pd12_delay_tick = HAL_GetTick();
                    cup_act_step = CUP_WAIT_SECOND_PB7;
                }
                break;
            case CUP_WAIT_SECOND_PA11_PD7:
                if ((HAL_GetTick() - pd12_delay_tick) >= 700U)
                {
                    gpio_pd7 = 0U;
                    gpio_pb7 = 1U;
                    pd12_delay_tick = HAL_GetTick();
                    cup_act_step = CUP_WAIT_SECOND_PB7;
                }
                break;
            case CUP_WAIT_SECOND_PB7:
                if ((HAL_GetTick() - pd12_delay_tick) >= 100U)
                {
                    gpio_pb7 = 0U;
                    Cup_ResetAction();
                }
                break;
            default:
                break;
        }
    }

}

static void SuctionCup_ProcessRemote(const send_to_cup_t *status)
{
    static uint16_t previous_keys;
    static bool previous_keys_valid;
    static bool previous_pa5;
    uint16_t keys;
    uint16_t pressed;
    bool pa5;

    if (status == NULL)
        return;

    cup_remote_switch_state = status->remote.switch_state;

    if (pc3_low_mode)
    {
        previous_keys_valid = false;
        return;
    }

    bool pa6_low_mode = (status->remote.switch_state & (1U << 0U)) != 0U;
    bool pa5_high_mode = (status->remote.switch_state & (1U << 1U)) == 0U;
    if (!pa6_low_mode || !pa5_high_mode)
    {
        previous_keys_valid = false;
        Cup_ResetAction();
        return;
    }

    keys = (uint16_t)status->remote.key[0];
    keys |= (uint16_t)((status->remote.key[1] & 1U) << 8U);

    if (!previous_keys_valid)
    {
        previous_keys = keys;
        previous_keys_valid = true;
        return;
    }

    pressed = (uint16_t)(keys & (uint16_t)~previous_keys);
    pa5 = ((status->remote.switch_state & (1U << 1U)) != 0U);
    if (pa5 != previous_pa5)
        Cup_ResetAction();
    previous_pa5 = pa5;

    if ((pressed & (1U << 2U)) != 0U)
        suction_enable ^= 1U;

    if ((pressed & (1U << 0U)) != 0U)
    {
        bool cup_release_wait = ((cup_act == CUP_ACT_PD14) || (cup_act == CUP_ACT_PD15)) &&
                                (cup_act_step == 3U);
        k0_press_step ^= 1U;
        Cup_ToggleValveGroups();
        if (cup_release_wait)
        {
            pd10_release_tick = HAL_GetTick();
            cup_act_step = 4U;
        }
        else
        {
            Cup_ResetAction();
        }
    }

    if ((pressed & (1U << 1U)) != 0U)
    {
        Cup_ResetAction();
        cup_act = CUP_ACT_PD11;
        cup_act_step = 0U;
        k0_press_step = 0U;
        pd13_press_step = 0U;
        pd14_press_step = 0U;
        pd15_press_step = 0U;
        pa8_press_step = 0U;
        gpio_pd7 = 0U;
        gpio_pb6 = 0U;
        gpio_pb7 = 0U;
        gpio_pd4 = 0U;
        gpio_pd3 = 0U;
        suction_target[ucup][2U] = 0.0f;
        suction_target[dcup][2U] = 0.0f;
    }

    if ((pressed & (1U << 3U)) != 0U)
    {
        bool pd13_first_press = (pd13_press_step == 0U);
        bool pd13_prepare_done_saved = pd13_prepare_done;

        Cup_ResetAction();
        pd13_prepare_done = pd13_prepare_done_saved;
        pd14_press_step = 0U;
        pd15_press_step = 0U;
        k0_press_step = 0U;
        pa8_press_step = 0U;
        cup_act = CUP_ACT_PD13;
        pd13_press_step = pd13_first_press ? 1U : 0U;
        pa8_press_step = 0U;
        gpio_pd7 = 1U;
        gpio_pb6 = 1U;
        gpio_pb7 = 0U;
        gpio_pd4 = 0U;

        if (pd13_first_press)
        {
            gpio_pd3 = 0U;
            suction_target[ucup][2U] = 0.0f;
            suction_target[dcup][2U] = 0.0f;
            cup_act_step = 0U;
        }
        else
        {
            gpio_pd3 = 1U;
            suction_target[ucup][2U] = 78.0f;
            pd13_dcup_delay_tick = HAL_GetTick();
            pd13_dcup_delay_pending = true;
            cup_act_step = 2U;
        }
    }

    if ((pressed & (1U << 4U)) != 0U)
    {
        bool second_press = (pd14_press_step != 0U);
        pd14_press_step = second_press ? 0U : 1U;
        Cup_ResetAction();
        pd15_press_step = 0U;
        pa8_press_step = 0U;
        gpio_pd3 = second_press ? 0U : 1U;
        suction_target[ucup][2U] = 0.0f;
        suction_target[dcup][2U] = second_press ? 0.0f : 280.0f;
        if (!second_press)
            Cup_SetTarget(330.0f, 830.0f, 99.0f, 94.0f);
        k0_press_step = 0U;
        cup_act = CUP_ACT_PD14;
        cup_act_step = second_press ? 2U : 0U;
    }

    if ((pressed & (1U << 5U)) != 0U)
    {
        bool second_press = (pd15_press_step != 0U);
        pd15_press_step = second_press ? 0U : 1U;
        Cup_ResetAction();
        pd14_press_step = 0U;
        pa8_press_step = 0U;
        gpio_pd3 = second_press ? 0U : 1U;
        suction_target[ucup][2U] = 0.0f;
        suction_target[dcup][2U] = second_press ? 0.0f : 280.0f;
        if (!second_press)
            Cup_SetTarget(330.0f, 830.0f, 99.0f, 94.0f);
        k0_press_step = 0U;
        cup_act = CUP_ACT_PD15;
        cup_act_step = second_press ? 2U : 0U;
    }

    if ((pressed & (1U << 6U)) != 0U)
    {
        bool first_press = (pa8_press_step == 0U);
        bool initial_home_pose = !pa8_initial_home_pose_done;
        pa8_press_step = first_press ? 1U : 0U;
        Cup_ResetAction();
        pd14_press_step = 0U;
        pd15_press_step = 0U;
        k0_press_step = 0U;
        pd13_press_step = 0U;
        cup_act = CUP_ACT_PA8;
        cup_act_step = first_press ? 0U : 2U;
        gpio_pd7 = 1U;
        gpio_pb6 = 1U;
        gpio_pb7 = 0U;
        gpio_pd4 = 0U;
        gpio_pd3 = first_press ? 0U : 1U;
        suction_target[ucup][2U] = first_press ? 0.0f : 78.0f;
        if (first_press)
        {
            suction_target[dcup][2U] = 0.0f;
        }
        else
        {
            pa8_dcup_delay_tick = HAL_GetTick();
            pa8_dcup_delay_pending = true;
        }
        pa8_home_pose_pending = first_press;
        if (initial_home_pose)
        {
            pa8_initial_home_pose_done = true;
            Cup_SetTarget(10.0f, 125.0f, 99.0f, 94.0f);
        }
    }

    if ((pressed & (1U << 7U)) != 0U)
    {
        if (cup_act == CUP_ACT_PA11)
        {
            if (pa11_second_press_ready)
            {
                gpio_pd3 = 0U;
                pd11_delay_tick = HAL_GetTick();
                cup_act_step = CUP_WAIT_SECOND_PA11_PD7;
            }
        }
        else
        {
            Cup_ResetAction();
            pa8_press_step = 0U;
            cup_act = CUP_ACT_PA11;
            cup_act_step = CUP_WAIT_INITIAL_125;
            pa11_second_press_ready = false;
            pa12_second_press_ready = false;
            gpio_pd7 = 0U;
            gpio_pb6 = 1U;
            gpio_pb7 = 0U;
            gpio_pd4 = 0U;
            suction_target[ucup][2U] = -98.0f;
            gpio_pd3 = 1U;
            Cup_SetTarget(610.0f, 125.0f, 99.0f, 94.0f);
        }
    }
    else if ((pressed & (1U << 8U)) != 0U)
    {
        if (cup_act == CUP_ACT_PA12)
        {
            if (pa12_second_press_ready)
            {
                gpio_pd7 = 0U;
                gpio_pb7 = 1U;
                pd12_delay_tick = HAL_GetTick();
                cup_act_step = CUP_WAIT_SECOND_PB7;
            }
        }
        else
        {
            Cup_ResetAction();
            pa8_press_step = 0U;
            pd13_press_step = 0U;
            pd14_press_step = 0U;
            pd15_press_step = 0U;
            k0_press_step = 0U;
            cup_act = CUP_ACT_PA12;
            cup_act_step = CUP_WAIT_INITIAL_125;
            pa11_second_press_ready = false;
            pa12_second_press_ready = false;
            gpio_pd7 = 0U;
            gpio_pb6 = 1U;
            gpio_pb7 = 0U;
            gpio_pd4 = 0U;
            suction_target[ucup][2U] = -98.0f;
            gpio_pd3 = 1U;
            Cup_SetTarget(610.0f, 125.0f, 99.0f, 94.0f);
        }
    }

    previous_keys = keys;
}

void SuctionCup_Service(void)
{
    unsigned i;
    volatile bool position_control_allowed;
    volatile bool motors_enabled;
    static bool previous_service_pc3_low_mode;
    static bool previous_service_pc3_valid;
    bool entering_manual_mode;

    entering_manual_mode = previous_service_pc3_valid &&
                           previous_service_pc3_low_mode && !pc3_low_mode;
    previous_service_pc3_low_mode = pc3_low_mode;
    previous_service_pc3_valid = true;

    motors_enabled = suction_enable != 0U;
    position_control_allowed = SuctionCup_PositionControlAllowed();
    cup_drive_allowed = motors_enabled;

    if (m3508_dcup[0].startup_zero_complete && !m3508_zero_complete_previous)
        suction_target[dcup][2U] = M3508_STARTUP_HOLD_DEG;
    m3508_zero_complete_previous = m3508_dcup[0].startup_zero_complete;

    if (cup_act_step == 1U && pd13_prepare_pending &&
        Cup_Reached(10.0f, 125.0f, 99.0f, 94.0f))
    {
        pd13_prepare_pending = false;
        pd13_prepare_done = true;
    }

    if (cup_drive_allowed && cup_act == CUP_ACT_PD13 && cup_act_step == 1U &&
        !pd13_prepare_pending)
    {
        (void)Cup_ServiceStp23lDistance();
    }
    else
    {
        stp23l_drive_speed[0] = false;
        stp23l_drive_speed[1] = false;
    }

    {
        if (!stp23l_drive_speed[0U])
            M2006_SetTargetDeferred(&m2006_ucup[0],
                                    motors_enabled ? M2006_MODE_POSITION : M2006_MODE_STOP,
                                    motors_enabled ? suction_target[ucup][0U] : 0.0f);
        bool down_ready = m2006_dcup[0].feedback_online; /* feedback_online 反馈值 */
        if (!stp23l_drive_speed[1U])
            M2006_SetTargetDeferred(&m2006_dcup[0], (cup_drive_allowed && down_ready) ? M2006_MODE_POSITION : M2006_MODE_STOP,
                                    (cup_drive_allowed && down_ready) ? suction_target[dcup][0U] : 0.0f);
    }
    {
        float rotation_target = suction_target[ucup][1U]; /* 按执行器和关节索引存储的目标值 */
        bool rotation_ready = rs05_ucup.feedback_valid;
        rs05_ucup.trajectory_time_s =
            (fabsf(rotation_target - suction_feedback_angle[ucup][1U]) > 90.0f)
                ? BR_EL05_UCUP_ROTATION_TRAJECTORY_TIME_S
                : BR_EL05_UCUP_TRAJECTORY_TIME_S;
        {
            static uint8_t previous_rs05_control_parameter;

            if (!entering_manual_mode &&
                (rs05_ucup_control_parameter == 2U) &&
                (previous_rs05_control_parameter != 2U))
            {
                RS05_StartMechanicalZeroCalibration(&rs05_ucup);
            }
            previous_rs05_control_parameter = rs05_ucup_control_parameter;

            if (!motors_enabled)
            {
                RS05_SetTargetBasic(&rs05_ucup, RS_MODE_STOP, 0.0f);
            }
            else if ((rs05_ucup_control_parameter == 1U) ||
                (rs05_ucup_control_parameter == 2U))
            {
                RS05_SetTargetBasic(&rs05_ucup, RS_MODE_DAMPING, 0.0f);
            }
            else
            {
                RS05_SetTargetMIT(&rs05_ucup, RS_MODE_MIT, 0.0f,
                                  (motors_enabled && rotation_ready) ? rotation_target : 0.0f);
            }
        }
        RS05_Service(&rs05_ucup);
    }
    {
        float down_rotation_target = suction_target[dcup][1U]; /* 按执行器和关节索引存储的目标值 */
        bool down_ready = m2006_dcup[1].feedback_online; /* feedback_online 反馈值 */

        m2006_dcup[1].trajectory_time_s =
            (fabsf(down_rotation_target - suction_feedback_angle[dcup][1U]) > 90.0f)
                ? BR_M2006_CUP1_ROTATION_TRAJECTORY_TIME_S
                : BR_M2006_CUP1_TRAJECTORY_TIME_S;
        M2006_SetTargetDeferred(&m2006_dcup[1], (cup_drive_allowed && down_ready) ? M2006_MODE_POSITION : M2006_MODE_STOP,
                                (cup_drive_allowed && down_ready) ? down_rotation_target : 0.0f);
    }
        M3508_SetTargetDeferred(&m3508_dcup[0],
                            (cup_drive_allowed && m3508_dcup[0].feedback_online) ? M3508_MODE_POSITION : M3508_MODE_STOP,
                            (cup_drive_allowed && m3508_dcup[0].feedback_online) ? suction_target[dcup][2U] : 0.0f);

    {
        static uint8_t previous_j4310_control_parameter;

        if ((j4310_ucup_control_parameter == 2U) &&
            (previous_j4310_control_parameter != 2U))
        {
            j4310_ucup.set_zero_position_request = 1U;
        }
        previous_j4310_control_parameter = j4310_ucup_control_parameter;

        if (!motors_enabled)
        {
            J4310_SetMode(&j4310_ucup, J4310_MODE_STOP);
        }
        else if ((j4310_ucup_control_parameter == 1U) ||
            (j4310_ucup_control_parameter == 2U))
        {
            J4310_SetMode(&j4310_ucup, J4310_MODE_DAMPING);
        }
        else
        {
            J4310_SetTargetMIT(&j4310_ucup, J4310_MODE_MIT, 0.0f,
                               (position_control_allowed && j4310_ucup.feedback.received) ? suction_target[ucup][2U] : 0.0f);
        }
    }

    Cup_ServiceAction();
    SuctionCup_SendGroupFrames();

    {
        static float previous_target[2][3]; /* 按执行器和关节索引存储的目标值 */
        unsigned side;
        unsigned axis;
        uint8_t changed = 0U;

        for (side = 0U; side < 2U; ++side)
        {
            for (axis = 0U; axis < 3U; ++axis)
            {
                if (previous_target[side][axis] != suction_target[side][axis])
                {
                    previous_target[side][axis] = suction_target[side][axis];
                    changed = 1U;
                }
            }
        }
        if (changed != 0U)
            ++cup_command_epoch;
    }
}

void SuctionCup_Task(void *argument)
{
    (void)argument;
    for (;;)
    {
        send_to_cup_t status;
        if (osMessageQueueGet(Cup_QueueHandle, &status, NULL, 0U) == osOK)
            SuctionCup_ProcessRemote(&status);
        SuctionCup_Service();
        osDelay((osKernelGetTickFreq() * 2U + 999U) / 1000U);
    }
}


