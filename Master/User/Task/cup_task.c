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

volatile float pd13_stp_normal_speed_rad_s = 25.0f; /* 正常推进角速度，单位为弧度每秒 */
volatile float pd13_stp_decel_speed_rad_s = 20.0f; /* 减速后的推进角速度，单位为弧度每秒 */
volatile float pd13_stp_decel_distance_cm = 8.0f; /* 减速距离，单位为厘米 */
volatile float pd13_stp_upper_stop_distance_cm = 3.6f; /* 上层停止距离，单位为厘米 */
volatile float pd13_stp_lower_stop_distance_cm = 2.6f; /* 下层停止距离，单位为厘米 */

volatile uint8_t suction_enable = 1U; /* 吸盘机构总使能状态 */
volatile uint8_t j4310_ucup_control_parameter = 0U; /* 上层 J4310 吸盘控制参数选择 */
volatile uint8_t rs05_ucup_control_parameter = 0U; /* 上层 RS05 吸盘控制参数选择 */
volatile float suction_target[2][3] = {{10.0f, 5.0f, 0.0f}, {10.0f, 5.0f, 5.0f}}; /* 按执行器和关节索引存储的目标值 */
volatile uint32_t cup_command_epoch = 0U; /* 杯体控制命令版本计数 */
volatile uint8_t stp23l_state; /* 杯体机构执行器控制参数 */
bool stp23l_started[2]; /* 功能使能或流程状态标志 */
bool stp23l_done[2]; /* 功能使能或流程状态标志 */
static cup_encoder_watch_t encoder_watch[2];

/* 同一时间只执行一个按键动作，延时和下层到位计时可共用。 */
static cup_action_t cup_act;
volatile uint8_t cup_act_step;
volatile bool cup_drive_allowed;
static uint32_t action_tick;
static cup_reach_timer_t release_timer;
static bool dcup_delay_pending;
static bool pd13_second_press;
static bool pa8_second_press;
static cup_action_t placement_second_press; /* 记录等待再次按下的放置键 */
static bool pa8_initial_home_pose_done;
volatile bool pd13_prepare_done;
volatile bool pd13_prepare_pending;

/* 四轴、单轴、区间和上层翻转到位查询分别计时。 */
static cup_reach_timer_t pose_timer, range_timer;
static float pose_target[4], range_target[2];
static cup_axis_wait_t j4310_wait[2]; /* 手动和自动流程分别计时 */

static cup_history_t previous;
static uint32_t last_send_tick;
static bool suction_position_hold;
static float suction_pc3_targets[2][3];
static float previous_target[2][3];
static volatile uint8_t cup_remote_switch_state;

__ALIGNED(32) volatile float suction_feedback_angle[2][3];
volatile float stp23l_up_distance_cm;
volatile float stp23l_down_distance_cm;

static STP23L_Handle up_stp23l; /* 杯体机构执行器控制参数 */
static STP23L_Handle down_stp23l; /* 杯体机构执行器控制参数 */

/* 保留测距推进的调试观测量。 */
volatile uint32_t cup_diag_stp_state;
volatile uint32_t cup_diag_ucup_skip_offline; /* 上层电机离线或未完成校零的次数 */
volatile uint32_t cup_diag_ucup_skip_idle; /* 上层尚未启动或已停止的次数 */
volatile uint32_t cup_diag_ucup_drive; /* 上层速度指令下发次数 */
volatile float cup_diag_ucup_distance; /* 上层测距值，单位为厘米 */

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
        encoder_watch[0].drive_speed = false;
        encoder_watch[1].drive_speed = false;
    }

    gpio_pd7 = 1U;
    gpio_pb6 = 1U;
    gpio_pb7 = 0U;
    gpio_pd4 = 0U;
    gpio_pd3 = 0U;
    suction_target[dcup][2U] = 0.0f;

    if (stp23l_state == 0U)
    {
        Cup_SetTarget(10.0f, 545.0f, 99.0f, 96.0f);
        stp23l_state = 1U;
    }
    else if (stp23l_state == 1U && Cup_Reached(10.0f, 545.0f, 99.0f, 96.0f))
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
                encoder_watch[side].drive_speed = false;
                continue;
            }
            if (!stp23l_started[side] && distance > 0.0f && distance <= 25.0f)
                stp23l_started[side] = true;
            if (!stp23l_started[side] || stp23l_done[side])
            {
                if (side == 0U)
                    cup_diag_ucup_skip_idle++;
                encoder_watch[side].drive_speed = false;
                continue;
            }
            const float stop_cm = side == ucup ? pd13_stp_upper_stop_distance_cm : pd13_stp_lower_stop_distance_cm;
            const bool at_limit = stp23l_has_limit && motor->position_rad >= stp23l_limit_deg * M2006_DEG_TO_RAD;
            cup_encoder_watch_t *watch = &encoder_watch[side];
            if (!(distance <= stop_cm || at_limit))
            {
                uint32_t now = HAL_GetTick();
                if (!watch->valid || watch->last_encoder != motor->total_encoder)
                {
                    watch->last_encoder = motor->total_encoder;
                    watch->change_tick = now;
                    watch->valid = true;
                }
                if ((uint32_t)(now - watch->change_tick) < STP23L_ENCODER_STALL_TIMEOUT_MS)
                {
                    bool slow = distance <= pd13_stp_decel_distance_cm ||
                                (stp23l_has_limit && motor->position_rad >=
                                 (stp23l_limit_deg - pd13_stp_decel_distance_cm) * M2006_DEG_TO_RAD);
                    float speed = slow ? pd13_stp_decel_speed_rad_s : pd13_stp_normal_speed_rad_s;
                    M2006_SetTargetDeferred(motor, M2006_MODE_SPEED, speed);
                    if (side == ucup)
                        cup_diag_ucup_drive++;
                    watch->drive_speed = true;
                    continue;
                }
            }
            /* 达到停止距离、触及行程限制或编码器停滞时保持当前位置。 */
            float hold_target = M2006_ClampPositionDegrees(motor, motor->position_rad * ARM_RAD_TO_DEG);
            M2006_SetTargetDeferred(motor, M2006_MODE_POSITION, hold_target);
            suction_target[side][0U] = hold_target;
            stp23l_done[side] = true;
            watch->drive_speed = false;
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
    release_timer.started = 0U;
    dcup_delay_pending = false;
    pd13_prepare_pending = false;
    pd13_prepare_done = false;
    stp23l_state = 0U;
    stp23l_started[0] = false;
    stp23l_started[1] = false;
    stp23l_done[0] = false;
    stp23l_done[1] = false;
    encoder_watch[0].drive_speed = false;
    encoder_watch[1].drive_speed = false;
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

    if (RS_OnFrame(&rs05_ucup, frame))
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

static bool SuctionCup_PositionControlAllowed(bool automatic)
{
    if (previous.pc3_valid && automatic != previous.pc3_low_mode)
    {
        /* 转手动时只同步有反馈的轴，转自动时记录目标并等待新命令。 */
        suction_position_hold = automatic;
        for (unsigned side = 0U; side < 2U; ++side)
        {
            for (unsigned axis = 0U; axis < 3U; ++axis)
            {
                if (automatic)
                {
                    suction_pc3_targets[side][axis] = suction_target[side][axis];
                    continue;
                }
                bool online = side == ucup
                    ? ((axis == 0U && m2006_ucup[0].feedback_online) || (axis == 1U && rs05_ucup.feedback_valid))
                    : (axis < 2U ? m2006_dcup[axis].feedback_online : m3508_dcup[0].feedback_online);
                if (online)
                    suction_target[side][axis] = suction_feedback_angle[side][axis];
            }
        }
    }
    previous.pc3_low_mode = automatic;
    previous.pc3_valid = true;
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
    if (pose_target[0] != ux || pose_target[1] != dx || pose_target[2] != uy || pose_target[3] != dy)
    {
        pose_target[0] = ux;
        pose_target[1] = dx;
        pose_target[2] = uy;
        pose_target[3] = dy;
        pose_timer.started = 0U;
    }

    bool reached = fabsf(suction_feedback_angle[ucup][0U] - ux) <= CUP_REACH_TOLERANCE_DEG &&
                   fabsf(suction_feedback_angle[dcup][0U] - dx) <= CUP_REACH_TOLERANCE_DEG &&
                   fabsf(suction_feedback_angle[ucup][1U] - uy) <= CUP_REACH_TOLERANCE_DEG &&
                   fabsf(suction_feedback_angle[dcup][1U] - dy) <= CUP_REACH_TOLERANCE_DEG;

    return Cup_ReachTimed(&pose_timer, reached);
}

bool Cup_M3508Reached(float minimum, float maximum)
{
    if (range_target[0] != minimum || range_target[1] != maximum)
    {
        range_target[0] = minimum;
        range_target[1] = maximum;
        range_timer.started = 0U;
    }
    bool reached = suction_feedback_angle[dcup][2U] >= minimum &&
                   suction_feedback_angle[dcup][2U] <= maximum && maximum - minimum <= 20.0f;
    return Cup_ReachTimed(&range_timer, reached);
}

bool Cup_J4310Reached(float target)
{
    cup_axis_wait_t *wait = &j4310_wait[pc3_low_mode != 0U];
    if (wait->target != target)
    {
        wait->target = target;
        wait->timer.started = 0U;
    }
    return Cup_ReachTimed(&wait->timer,
                          fabsf(suction_feedback_angle[ucup][2U] - target) <= CUP_REACH_TOLERANCE_DEG);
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
        if (cup_act_step == 0U && Cup_J4310Reached(0.0f))
        {
            gpio_pd3 = 0U;
            Cup_SetTarget(10.0f, 125.0f, 99.0f, 96.0f);
            cup_act_step = 1U;
        }
        return;
    }

    if (dcup_delay_pending && (cup_act == CUP_ACT_PD13 || cup_act == CUP_ACT_PA8) &&
        (HAL_GetTick() - action_tick) >= CUP_DCUP_SECOND_PRESS_DELAY_MS)
    {
        suction_target[dcup][2U] = 600.0f;
        dcup_delay_pending = false;
    }

    if (cup_act == CUP_ACT_PD13)
    {
        if (cup_act_step == 0U && Cup_J4310Reached(0.0f))
        {
            if (!pd13_prepare_done)
            {
                Cup_SetTarget(10.0f, 125.0f, 99.0f, 96.0f);
                pd13_prepare_pending = true;
            }
            cup_act_step = 1U;
        }
        else if (cup_act_step == 1U && pd13_prepare_pending)
        {
            if (Cup_Reached(10.0f, 125.0f, 99.0f, 96.0f))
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

    if (cup_act == CUP_ACT_PD14 || cup_act == CUP_ACT_PD15)
    {
        if (cup_act_step == 0U && Cup_J4310Reached(0.0f))
        {
            if (cup_act == CUP_ACT_PD14)
                Cup_SetTarget(330.0f, 830.0f, 189.0f, 186.0f);
            else
                Cup_SetTarget(330.0f, 830.0f, 9.0f, 6.0f);
            cup_act_step = 1U;
        }
        else if (cup_act_step == 2U && Cup_M3508Reached(0.0f, 10.0f))
            cup_act_step = 3U;
        else if (cup_act_step == 4U && (HAL_GetTick() - action_tick) >= 400U)
        {
            gpio_pd7 = 0U;
            gpio_pb6 = 0U;
            gpio_pb7 = 0U;
            gpio_pd4 = 0U;
            cup_act_step = 5U;
        }
        else if (cup_act_step == 5U && (HAL_GetTick() - action_tick) >= 500U)
        {
            Cup_SetTarget(10.0f, 125.0f, 99.0f, 96.0f);
            cup_act = CUP_ACT_NONE;
            cup_act_step = 0U;
        }
        return;
    }

    if (cup_act == CUP_ACT_PA8)
    {
        if (cup_act_step == 0U && Cup_Reached(10.0f, 125.0f, 99.0f, 96.0f))
        {
            Cup_SetTarget(435.0f, 780.0f, 99.0f, 96.0f);
            cup_act_step = 1U;
        }
        else if (cup_act_step == 2U && Cup_M3508Reached(820.0f, 840.0f))
        {
            Cup_SetTarget(10.0f, 125.0f, 99.0f, 96.0f);
            cup_act_step = 3U;
        }
        return;
    }

    if (cup_act != CUP_ACT_PA11 && cup_act != CUP_ACT_PA12)
        return;
    if (pc3_low_mode)
    {
        Cup_ResetAction();
        return;
    }

    switch (cup_act_step)
    {
        case CUP_WAIT_INITIAL_125:
            if (Cup_Reached(610.0f, 125.0f, 99.0f, 96.0f))
            {
                Cup_SetTarget(610.0f, 780.0f, 99.0f, 96.0f);
                cup_act_step = CUP_WAIT_780;
            }
            break;
        case CUP_WAIT_780:
            if (Cup_Reached(610.0f, 780.0f, 99.0f, 96.0f))
            {
                suction_target[dcup][2U] = 200.0f;
                cup_act_step = CUP_WAIT_DCUP_200;
            }
            break;
        case CUP_WAIT_DCUP_200:
            if (Cup_ReachTimed(&release_timer, fabsf(suction_feedback_angle[dcup][2U] - 200.0f) <= CUP_REACH_TOLERANCE_DEG))
            {
                Cup_SetTarget(610.0f, 50.0f, 99.0f, 96.0f);
                gpio_pd7 = 1U;
                cup_act_step = CUP_WAIT_50;
            }
            break;
        case CUP_WAIT_50:
            if (Cup_Reached(610.0f, 50.0f, 99.0f, 96.0f))
            {
                suction_target[dcup][2U] = 360.0f;
                cup_act_step = CUP_WAIT_DCUP_360;
            }
            break;
        case CUP_WAIT_DCUP_360:
            if (Cup_ReachTimed(&release_timer, fabsf(suction_feedback_angle[dcup][2U] - 360.0f) <= CUP_REACH_TOLERANCE_DEG))
            {
                action_tick = HAL_GetTick();
                cup_act_step = CUP_WAIT_BEFORE_RELEASE;
            }
            break;
        case CUP_WAIT_BEFORE_RELEASE:
            if ((HAL_GetTick() - action_tick) >= 500U)
            {
                gpio_pb6 = 0U;
                gpio_pd4 = 1U;
                suction_target[ucup][2U] = 0.0f;
                action_tick = HAL_GetTick();
                cup_act_step = CUP_WAIT_AFTER_RELEASE;
            }
            break;
        case CUP_WAIT_AFTER_RELEASE:
            if ((HAL_GetTick() - action_tick) >= 500U)
            {
                gpio_pd4 = 0U;
                suction_target[dcup][2U] = 5.0f;
                if (cup_act == CUP_ACT_PA11)
                {
                    Cup_SetTarget(330.0f, 125.0f, 9.0f, 6.0f);
                    cup_act_step = CUP_WAIT_SECOND_PRESS;
                }
                else
                {
                    Cup_SetTarget(10.0f, 125.0f, 99.0f, 96.0f);
                    cup_act_step = CUP_WAIT_PA12_FINAL;
                }
            }
            break;
        case CUP_WAIT_PA12_FINAL:
            if (Cup_Reached(10.0f, 125.0f, 99.0f, 96.0f))
            {
                gpio_pd3 = 0U;
                cup_act_step = CUP_WAIT_SECOND_PRESS;
            }
            break;
        case CUP_WAIT_SECOND_PA11_PD7:
            if ((HAL_GetTick() - action_tick) >= 700U)
            {
                gpio_pd7 = 0U;
                gpio_pb7 = 1U;
                action_tick = HAL_GetTick();
                cup_act_step = CUP_WAIT_SECOND_PB7;
            }
            break;
        case CUP_WAIT_SECOND_PB7:
            if ((HAL_GetTick() - action_tick) >= 100U)
            {
                gpio_pb7 = 0U;
                Cup_ResetAction();
            }
            break;
        default:
            break;
    }
}

static void Cup_StartPickup(cup_action_t action)
{
    const bool is_pd13 = action == CUP_ACT_PD13;
    const bool second = is_pd13 ? pd13_second_press : pa8_second_press;
    const bool prepared = pd13_prepare_done;
    Cup_ResetAction();
    if (is_pd13)
        pd13_prepare_done = prepared;
    pd13_second_press = is_pd13 && !second;
    pa8_second_press = !is_pd13 && !second;
    placement_second_press = CUP_ACT_NONE;
    cup_act = action;
    cup_act_step = second ? 2U : 0U;
    gpio_pd7 = 1U;
    gpio_pb6 = 1U;
    gpio_pb7 = 0U;
    gpio_pd4 = 0U;
    gpio_pd3 = second ? 1U : 0U;
    suction_target[ucup][2U] = second ? 78.0f : 0.0f;
    if (second)
    {
        action_tick = HAL_GetTick();
        dcup_delay_pending = true;
    }
    else
        suction_target[dcup][2U] = 0.0f;

    if (!is_pd13 && !pa8_initial_home_pose_done)
    {
        pa8_initial_home_pose_done = true;
        Cup_SetTarget(10.0f, 125.0f, 99.0f, 96.0f);
    }
}

static void Cup_StartPlacement(cup_action_t action)
{
    const bool second = placement_second_press == action;
    placement_second_press = second ? CUP_ACT_NONE : action;
    Cup_ResetAction();
    pa8_second_press = false;
    gpio_pd3 = second ? 0U : 1U;
    suction_target[ucup][2U] = 0.0f;
    suction_target[dcup][2U] = second ? 0.0f : 280.0f;
    if (!second)
        Cup_SetTarget(330.0f, 830.0f, 99.0f, 96.0f);
    cup_act = action;
    cup_act_step = second ? 2U : 0U;
}

static void Cup_ProcessReleaseKey(cup_action_t action)
{
    if (cup_act != action)
    {
        Cup_ResetAction();
        pa8_second_press = false;
        if (action == CUP_ACT_PA12)
        {
            pd13_second_press = false;
            placement_second_press = CUP_ACT_NONE;
        }
        cup_act = action;
        cup_act_step = CUP_WAIT_INITIAL_125;
        gpio_pd7 = 0U;
        gpio_pb6 = 1U;
        gpio_pb7 = 0U;
        gpio_pd4 = 0U;
        suction_target[ucup][2U] = -98.0f;
        gpio_pd3 = 1U;
        Cup_SetTarget(610.0f, 125.0f, 99.0f, 96.0f);
        return;
    }

    /* 再次松键允许在释放过程中重新开始计时。 */
    if (cup_act_step != CUP_WAIT_SECOND_PRESS && cup_act_step != CUP_WAIT_SECOND_PA11_PD7 &&
        cup_act_step != CUP_WAIT_SECOND_PB7)
        return;
    if (action == CUP_ACT_PA11)
    {
        gpio_pd3 = 0U;
        action_tick = HAL_GetTick();
        cup_act_step = CUP_WAIT_SECOND_PA11_PD7;
    }
    else
    {
        gpio_pd7 = 0U;
        gpio_pb7 = 1U;
        action_tick = HAL_GetTick();
        cup_act_step = CUP_WAIT_SECOND_PB7;
    }
}

static void SuctionCup_ProcessRemote(const send_to_cup_t *status)
{
    if (status == NULL)
        return;

    cup_remote_switch_state = status->remote.switch_state;

    if (pc3_low_mode)
    {
        previous.previous_held = 0U;
        return;
    }

    const bool pa6_low_mode = (cup_remote_switch_state & 1U) != 0U;
    const bool pa5_low_mode = (cup_remote_switch_state & 2U) != 0U;
    if (!pa6_low_mode || pa5_low_mode)
    {
        previous.previous_held = 0U;
        Cup_ResetAction();
        return;
    }

    const uint16_t held = Remote_UpperHeld(&status->remote) & 0x01FFU;
    /* 松开时只推进一次，长按期间不重置吸盘动作计时。 */
    const uint16_t released = Remote_Released(&previous.previous_held, held, status->remote.online);

    if ((released & (1U << 2U)) != 0U)
        suction_enable ^= 1U;

    if ((released & (1U << 0U)) != 0U)
    {
        bool cup_release_wait = ((cup_act == CUP_ACT_PD14) || (cup_act == CUP_ACT_PD15)) &&
                                (cup_act_step == 3U);
        Cup_ToggleValveGroups();
        if (cup_release_wait)
        {
            action_tick = HAL_GetTick();
            cup_act_step = 4U;
        }
        else
        {
            Cup_ResetAction();
        }
    }

    if ((released & (1U << 1U)) != 0U)
    {
        Cup_ResetAction();
        cup_act = CUP_ACT_PD11;
        pd13_second_press = false;
        placement_second_press = CUP_ACT_NONE;
        pa8_second_press = false;
        gpio_pd7 = 0U;
        gpio_pb6 = 0U;
        gpio_pb7 = 0U;
        gpio_pd4 = 0U;
        gpio_pd3 = 0U;
        suction_target[ucup][2U] = 0.0f;
        suction_target[dcup][2U] = 0.0f;
    }

    /* 各按键按原有顺序独立处理，组合按键仍可在同一周期内依次生效。 */
    if (released & (1U << 3U))
        Cup_StartPickup(CUP_ACT_PD13);
    if (released & (1U << 4U))
        Cup_StartPlacement(CUP_ACT_PD14);
    if (released & (1U << 5U))
        Cup_StartPlacement(CUP_ACT_PD15);
    if (released & (1U << 6U))
        Cup_StartPickup(CUP_ACT_PA8);
    if (released & (1U << 7U))
        Cup_ProcessReleaseKey(CUP_ACT_PA11);
    else if (released & (1U << 8U))
        Cup_ProcessReleaseKey(CUP_ACT_PA12);
}

/* 上电等待首帧时保留回零请求，关闭使能或运行中掉线仍立即停止。 */
static void Cup_SetDownPosition(dji_motor_t *motor, float degrees)
{
    if (cup_drive_allowed && motor->startup_zero_calibrating && !motor->received)
        return;
    if (cup_drive_allowed && motor->feedback_online)
        DJI_SetTargetDeferred(motor, DJI_MODE_POSITION, degrees);
    else
        DJI_SetTargetDeferred(motor, DJI_MODE_STOP, 0.0f);
}

void SuctionCup_Service(void)
{
    const bool automatic = pc3_low_mode != 0U;
    const bool entering_manual_mode = previous.pc3_valid && previous.pc3_low_mode && !automatic;
    const bool motors_enabled = suction_enable != 0U;
    const bool position_control_allowed = SuctionCup_PositionControlAllowed(automatic);
    cup_drive_allowed = motors_enabled;

    if (m3508_dcup[0].startup_zero_complete && !previous.m3508_zero_complete)
        suction_target[dcup][2U] = M3508_STARTUP_HOLD_DEG;
    previous.m3508_zero_complete = m3508_dcup[0].startup_zero_complete;

    if (cup_act_step == 1U && pd13_prepare_pending &&
        Cup_Reached(10.0f, 125.0f, 99.0f, 96.0f))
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
        encoder_watch[0].drive_speed = false;
        encoder_watch[1].drive_speed = false;
    }

    if (!encoder_watch[ucup].drive_speed)
        M2006_SetTargetDeferred(&m2006_ucup[0], motors_enabled ? M2006_MODE_POSITION : M2006_MODE_STOP,
                                motors_enabled ? suction_target[ucup][0U] : 0.0f);
    if (!encoder_watch[dcup].drive_speed)
        Cup_SetDownPosition(&m2006_dcup[0], suction_target[dcup][0U]);

    const float rotation_target = suction_target[ucup][1U];
    const bool rotation_ready = rs05_ucup.feedback_valid;
    rs05_ucup.trajectory_time_s = fabsf(rotation_target - suction_feedback_angle[ucup][1U]) > 90.0f
        ? cup_trajectory.el05_ucup_rotation_time_s : cup_trajectory.el05_ucup_time_s;
    if (!entering_manual_mode && rs05_ucup_control_parameter == 2U && previous.rs05_control != 2U)
        RS05_StartMechanicalZeroCalibration(&rs05_ucup);
    previous.rs05_control = rs05_ucup_control_parameter;
    if (!motors_enabled)
        RS_SetTargetBasic(&rs05_ucup, RS_MODE_STOP, 0.0f);
    else if (rs05_ucup_control_parameter == 1U || rs05_ucup_control_parameter == 2U)
        RS_SetTargetBasic(&rs05_ucup, RS_MODE_DAMPING, 0.0f);
    else
        RS_SetTargetMIT(&rs05_ucup, RS_MODE_MIT, 0.0f, rotation_ready ? rotation_target : 0.0f);
    RS_Service(&rs05_ucup);

    const float down_rotation_target = suction_target[dcup][1U];
    m2006_dcup[1].trajectory_time_s = fabsf(down_rotation_target - suction_feedback_angle[dcup][1U]) > 90.0f
        ? cup_trajectory.m2006_cup1_rotation_time_s : cup_trajectory.m2006_cup1_time_s;
    Cup_SetDownPosition(&m2006_dcup[1], down_rotation_target);
    Cup_SetDownPosition(&m3508_dcup[0], suction_target[dcup][2U]);

    if (j4310_ucup_control_parameter == 2U && previous.j4310_control != 2U)
        j4310_ucup.set_zero_position_request = 1U;
    previous.j4310_control = j4310_ucup_control_parameter;
    if (!motors_enabled)
        J4310_SetMode(&j4310_ucup, J4310_MODE_STOP);
    else if (j4310_ucup_control_parameter == 1U || j4310_ucup_control_parameter == 2U)
        J4310_SetMode(&j4310_ucup, J4310_MODE_DAMPING);
    else
        J4310_SetTargetMIT(&j4310_ucup, J4310_MODE_MIT, 0.0f,
                           (position_control_allowed && j4310_ucup.feedback.received) ? suction_target[ucup][2U] : 0.0f);

    Cup_ServiceAction();
    SuctionCup_SendGroupFrames();

    bool changed = false;
    for (unsigned side = 0U; side < 2U; ++side)
    {
        for (unsigned axis = 0U; axis < 3U; ++axis)
        {
            if (previous_target[side][axis] != suction_target[side][axis])
            {
                previous_target[side][axis] = suction_target[side][axis];
                changed = true;
            }
        }
    }
    if (changed)
        ++cup_command_epoch;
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

