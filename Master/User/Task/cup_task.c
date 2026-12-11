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

volatile float pd13_stp_normal_speed_rad_s = 25.0f;
volatile float pd13_stp_decel_speed_rad_s = 20.0f;
volatile float pd13_stp_decel_distance_cm = 10.0f;
volatile float pd13_stp_upper_stop_distance_cm = 1.0f;
volatile float pd13_stp_lower_stop_distance_cm = 2.5f;

volatile uint8_t suction_enable = 1U;
volatile uint8_t j4310_ucup_control_parameter = 0U;
volatile uint8_t rs05_ucup_control_parameter = 0U;
volatile float suction_target[2][3] = {{5.0f, 5.0f, 0.0f}, {5.0f, 5.0f, 5.0f}};
volatile uint8_t stp23l_state;
bool stp23l_started[2];
bool stp23l_done[2];
static uint32_t stp23l_drive_tick[2];
static bool stp23l_drive_speed[2];
static bool Cup_Stp23lDrivesM2006(unsigned side);
static bool pd13_position_second_group;
static cup_action_t cup_act;
static uint8_t cup_act_step;
static uint8_t pd13_press_step, pd14_press_step, pd15_press_step, pa8_press_step, pa11_press_step, pa12_press_step, k0_press_step;
static uint32_t pd10_release_tick;
static bool pd13_prepare_done;
static bool pd13_prepare_pending; 
static bool pa8_home_pose_pending;
static void Cup_ServiceAction(void);
static bool Cup_Reached(float ux, float dx, float uy, float dy);
static bool suction_position_hold;
static bool suction_previous_pc3;
static bool suction_previous_pc3_valid;
static bool m3508_zero_complete_previous;
static float suction_pc3_targets[2][3];

static bool SuctionCup_StartupZeroActive(void)
{
    return m2006_ucup[0].startup_zero_calibrating ||
           RS05_IsMechanicalZeroCalibrationPending(&rs05_ucup) ||
           m2006_dcup[0].startup_zero_calibrating ||
           m2006_dcup[1].startup_zero_calibrating ||
           m3508_dcup[0].startup_zero_calibrating;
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

static bool Cup_Stp23lDrivesM2006(unsigned side)
{
    return stp23l_drive_speed[side] &&
           (uint32_t)(HAL_GetTick() - stp23l_drive_tick[side]) <= STP23L_DRIVE_HOLD_MS;
}

static bool SuctionCup_PositionControlAllowed(void)
{
    bool pc3 = PC3 != 0U;
    unsigned side;
    unsigned axis;

    if (!suction_previous_pc3_valid)
    {
        suction_previous_pc3 = pc3;
        suction_previous_pc3_valid = true;
    }
    else if (pc3 != suction_previous_pc3)
    {
        if (pc3)
        {
            /* Entering automatic mode keeps both cups at their current feedback positions. */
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
        suction_previous_pc3 = pc3;
    }
    if (suction_position_hold && SuctionCup_TargetsChanged())
        suction_position_hold = false;
    /* Startup zero calibration always has priority over the PC3 mode. */
    return SuctionCup_StartupZeroActive() || !suction_position_hold;
}

volatile uint32_t cup_motor_offline_count = 0U;
volatile uint32_t cup_motor_recover_count = 0U;
static bool cup_motor_online_prev[6];

__ALIGNED(32) volatile float suction_feedback_angle[2][3];
volatile float stp23l_up_distance_cm;
volatile float stp23l_down_distance_cm;

static STP23L_Handle up_stp23l;
static STP23L_Handle down_stp23l;

/* Update the published value only after the official parser accepts a complete frame. */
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

void SuctionCup_Init(void)
{
    STP23L_Init(&up_stp23l);
    STP23L_Init(&down_stp23l);
    (void)BspUart_RegisterRxCallback(BSP_UART_UP_STP23L, UStp23lRx);
    (void)BspUart_RegisterRxCallback(BSP_UART_DOWN_STP23L, DStp23lRx);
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
    int16_t can2_current[4] = {0};
    int16_t can2_high_current[4] = {0};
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

    /* PC3 must not disable the upper board while either motor is calibrating. */
    J4310_Service(&j4310_ucup, 0.0f, HAL_GetTick());
    XpDjBoard_SendTargets((suction_enable != 0U || SuctionCup_StartupZeroActive()) ? 1U : 0U);
}
static void SuctionCup_MotorWatchdog(void)
{
    bool online_now[6];
    unsigned i;

    for (i = 0U; i < 2U; i++)
    {
        if (i == 0U && m2006_ucup[0].feedback_online)
        {
            if (m2006_ucup[i].feedback_age_cycles < M2006_FEEDBACK_TIMEOUT_CYCLES)
            {
                m2006_ucup[0].feedback_age_cycles++;
            }
            else
            {
                m2006_ucup[0].feedback_online = false;
            }
        }
        if (m2006_dcup[i].feedback_online)
        {
            if (m2006_dcup[i].feedback_age_cycles < M2006_FEEDBACK_TIMEOUT_CYCLES)
            {
                m2006_dcup[i].feedback_age_cycles++;
            }
            else
            {
                m2006_dcup[i].feedback_online = false;
            }
        }
        online_now[i] = (i == 0U) ? m2006_ucup[0].feedback_online : rs05_ucup.feedback_valid;
        online_now[i + 2U] = m2006_dcup[i].feedback_online;
    }
    if (m3508_dcup[0].feedback_online)
    {
        if (m3508_dcup[0].feedback_age_cycles < M3508_FEEDBACK_TIMEOUT_CYCLES)
        {
            m3508_dcup[0].feedback_age_cycles++;
        }
        else
        {
            m3508_dcup[0].feedback_online = false;
        }
    }
    online_now[4] = m3508_dcup[0].feedback_online;
    if (rs05_ucup.feedback_valid && (uint32_t)(HAL_GetTick() - rs05_ucup.last_feedback_tick) > 50U)
        rs05_ucup.feedback_valid = false;
    online_now[5] = rs05_ucup.feedback_valid;

    for (i = 0U; i < 6U; i++)
    {
        if (cup_motor_online_prev[i] && !online_now[i])
        {
            cup_motor_offline_count++;
        }
        else if (!cup_motor_online_prev[i] && online_now[i])
        {
            cup_motor_recover_count++;
        }
        cup_motor_online_prev[i] = online_now[i];
    }
}

/* STP23L 抓取阶段诊断：在 Keil 里看这几个变量即可判断上吸盘停在哪一步。 */
volatile uint32_t cup_diag_stp_state;
volatile uint32_t cup_diag_ucup_skip_offline;
volatile uint32_t cup_diag_ucup_skip_idle;
volatile uint32_t cup_diag_ucup_drive;
volatile float    cup_diag_ucup_distance;

void Cup_ServiceLFirstCatchStp23l(void)
{
    m2006_t *motors[2] = {&m2006_ucup[0], &m2006_dcup[0]};
    const volatile float *distances[2] = {&stp23l_up_distance_cm, &stp23l_down_distance_cm};
    unsigned side;

    cup_diag_stp_state = stp23l_state;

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
        Cup_SetTarget(5.0f, 545.0f, 95.0f, 100.0f);
        stp23l_state = 1U;
    }
    else if (stp23l_state == 1U && Cup_Reached(5.0f, 545.0f, 95.0f, 100.0f))
    {
        if (suction_feedback_angle[ucup][1U] >= 80.0f && suction_feedback_angle[ucup][1U] <= 100.0f &&
            suction_feedback_angle[dcup][1U] >= 80.0f && suction_feedback_angle[dcup][1U] <= 100.0f)
        {
            stp23l_state = 2U;
        }
    }
    else if (stp23l_state == 2U)
    {
        for (side = 0U; side < 2U; ++side)
        {
            m2006_t *motor = motors[side];
            float distance = *distances[side];
            if (side == 0U)
                cup_diag_ucup_distance = distance;
            /* STP23L 用独立限位：0 表示不按角度截断，只等测距到位。 */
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
            /* 距离为 0 表示这一侧还没有收到过有效帧，不能当成“已经贴住” */
            if (!stp23l_started[side] && distance > 0.0f && distance <= 25.0f)
                stp23l_started[side] = true;
            if (!stp23l_started[side] || stp23l_done[side])
            {
                if (side == 0U)
                    cup_diag_ucup_skip_idle++;
                stp23l_drive_speed[side] = false;
                continue;
            }
            if (distance <= (side == 0U ? 1.0f : 2.5f) ||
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
                float speed = (distance <= 10.0f ||
                               (stp23l_has_limit &&
                                motor->position_rad >= (stp23l_limit_deg - 10.0f) * M2006_DEG_TO_RAD))
                                  ? 8.0f : 20.0f;
                M2006_SetTargetDeferred(motor, M2006_MODE_SPEED, speed);
                if (side == 0U)
                    cup_diag_ucup_drive++;
                stp23l_drive_speed[side] = true;
                stp23l_drive_tick[side] = HAL_GetTick();
            }
        }
        if (stp23l_done[0] && stp23l_done[1])
            stp23l_state = 3U;
    }
}
void SuctionCup_Service(void)
{
    unsigned i;
    bool position_control_allowed;
    SuctionCup_MotorWatchdog();

    position_control_allowed = SuctionCup_PositionControlAllowed();

    if (m3508_dcup[0].startup_zero_complete && !m3508_zero_complete_previous)
        suction_target[dcup][2U] = M3508_STARTUP_HOLD_DEG;
    m3508_zero_complete_previous = m3508_dcup[0].startup_zero_complete;

    if (position_control_allowed && cup_act == CUP_ACT_PD13 && cup_act_step == 1U &&
        !pd13_prepare_pending)
        Cup_ServiceLFirstCatchStp23l();

    {
        if (!Cup_Stp23lDrivesM2006(0U))
            M2006_SetTargetDeferred(&m2006_ucup[0], M2006_MODE_POSITION, suction_target[ucup][0U]);
        bool down_ready = m2006_dcup[0].feedback_online;
        if (!Cup_Stp23lDrivesM2006(1U))
            M2006_SetTargetDeferred(&m2006_dcup[0], (position_control_allowed && down_ready) ? M2006_MODE_POSITION : M2006_MODE_STOP,
                                    (position_control_allowed && down_ready) ? suction_target[dcup][0U] : 0.0f);
    }
    {
        float rotation_target = suction_target[ucup][1U];
        bool rotation_ready = rs05_ucup.feedback_valid;
        bool rotation_returning = rotation_target <= 10.0f &&
                                  suction_feedback_angle[ucup][1U] > 100.0f;
        rs05_ucup.trajectory_time_s =
            (rotation_target > 100.0f || rotation_returning)
                ? BR_EL05_UCUP_ROTATION_TRAJECTORY_TIME_S
                : BR_EL05_UCUP_TRAJECTORY_TIME_S;
        {
            static uint8_t previous_rs05_control_parameter;

            if ((rs05_ucup_control_parameter == 2U) &&
                (previous_rs05_control_parameter != 2U))
            {
                RS05_StartMechanicalZeroCalibration(&rs05_ucup);
            }
            previous_rs05_control_parameter = rs05_ucup_control_parameter;

            if ((rs05_ucup_control_parameter == 1U) ||
                (rs05_ucup_control_parameter == 2U))
            {
                RS05_SetTargetBasic(&rs05_ucup, RS_MODE_DAMPING, 0.0f);
            }
            else
            {
                RS05_SetTargetMIT(&rs05_ucup, RS_MODE_MIT, 0.0f,
                                  (position_control_allowed && rotation_ready) ? rotation_target : 0.0f);
            }
        }
        RS05_Service(&rs05_ucup);
    }
    {
        float down_rotation_target = suction_target[dcup][1U];
        bool down_rotation_returning = down_rotation_target <= 10.0f &&
                                       suction_feedback_angle[dcup][1U] > 100.0f;
        bool down_ready = m2006_dcup[1].feedback_online;

        m2006_dcup[1].trajectory_time_s =
            (down_rotation_target > 100.0f || down_rotation_returning)
                ? BR_M2006_CUP1_ROTATION_TRAJECTORY_TIME_S
                : BR_M2006_CUP1_TRAJECTORY_TIME_S;
        M2006_SetTargetDeferred(&m2006_dcup[1], (position_control_allowed && down_ready) ? M2006_MODE_POSITION : M2006_MODE_STOP,
                                (position_control_allowed && down_ready) ? down_rotation_target : 0.0f);
    }
    M3508_SetTargetDeferred(&m3508_dcup[0],
                            (position_control_allowed && m3508_dcup[0].feedback_online) ? M3508_MODE_POSITION : M3508_MODE_STOP,
                            (position_control_allowed && m3508_dcup[0].feedback_online) ? suction_target[dcup][2U] : 0.0f);

    {
        static uint8_t previous_j4310_control_parameter;

        if ((j4310_ucup_control_parameter == 2U) &&
            (previous_j4310_control_parameter != 2U))
        {
            j4310_ucup.set_zero_position_request = 1U;
        }
        previous_j4310_control_parameter = j4310_ucup_control_parameter;

        if ((j4310_ucup_control_parameter == 1U) ||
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
}

void Cup_ResetAction(void)
{
    cup_act = CUP_ACT_NONE;
    cup_act_step = 0U;
    pd13_prepare_pending = false;
    pd13_prepare_done = false;   /* 其它按键/模式切换会重新回到“第一次按下”的流程 */
    stp23l_state = 0U;
    stp23l_started[0] = false;
    stp23l_started[1] = false;
    stp23l_done[0] = false;
    stp23l_done[1] = false;
    stp23l_drive_speed[0] = false;
    stp23l_drive_speed[1] = false;
}

void Cup_SetTarget(float ux, float dx, float uy, float dy)
{
    suction_target[ucup][0U] = ux;
    suction_target[dcup][0U] = dx;
    suction_target[ucup][1U] = uy;
    suction_target[dcup][1U] = dy;
}

static bool Cup_Reached(float ux, float dx, float uy, float dy)
{
    return fabsf(suction_feedback_angle[ucup][0U] - ux) <= 5.0f &&
           fabsf(suction_feedback_angle[dcup][0U] - dx) <= 5.0f &&
           fabsf(suction_feedback_angle[ucup][1U] - uy) <= 5.0f &&
		   fabsf(suction_feedback_angle[dcup][1U] - dy) <= 5.0f;
}

static bool Cup_AxisReached(unsigned side, unsigned axis, float target)
{
    return fabsf(suction_feedback_angle[side][axis] - target) <= 5.0f;
}

static bool Cup_M3508InRange(float minimum, float maximum)
{
    return suction_feedback_angle[dcup][2U] >= minimum &&
           suction_feedback_angle[dcup][2U] <= maximum;
}

static void Cup_ServiceAction(void)
{
    if (cup_act == CUP_ACT_NONE)
        return;

    if (cup_act == CUP_ACT_PD11)
    {
        if (cup_act_step == 0U && Cup_AxisReached(ucup, 2U, 0.0f))
        {
            gpio_pd3 = 0U;
            Cup_SetTarget(5.0f, 545.0f, 95.0f, 100.0f);
            cup_act_step = 1U;
        }
        return;
    }

    if (cup_act == CUP_ACT_PA12)
    {
        if (cup_act_step == 0U && Cup_M3508InRange(345.0f, 355.0f))
            cup_act_step = 1U;
        return;
    }

    if (cup_act == CUP_ACT_PA8)
    {
        if (cup_act_step == 0U &&
            (!pa8_home_pose_pending || Cup_Reached(5.0f, 125.0f, 95.0f, 100.0f) && Cup_M3508InRange(0.0f, 10.0f)))
        {
            pa8_home_pose_pending = false;
            Cup_SetTarget(335.0f, 780.0f, 95.0f, 100.0f);
            cup_act_step = 1U;
        }
        else if (cup_act_step == 2U && Cup_M3508InRange(835.0f, 845.0f))
        {

            Cup_SetTarget(5.0f, 125.0f, 95.0f, 100.0f);
            cup_act_step = 3U;
        }
        return;
    }

    if (cup_act == CUP_ACT_PD14 || cup_act == CUP_ACT_PD15)
    {
        if (cup_act_step == 0U && Cup_AxisReached(ucup, 2U, 0.0f))
        {
            Cup_SetTarget(335.0f, 830.0f, cup_act == CUP_ACT_PD14 ? 185.0f : 5.0f, cup_act == CUP_ACT_PD14 ? 190.0f : 10.0f);
            cup_act_step = 1U;
        }
        else if (cup_act_step == 2U && Cup_M3508InRange(0.0f, 10.0f))
        {
            /* M3508 回到 0–10°：不动四路阀，只切到等 PD10。 */
            cup_act_step = 3U;
        }
        else if (cup_act_step == 4U && (HAL_GetTick() - pd10_release_tick) >= 400U)
        {
            /* PD10 按下满 400ms：先关掉四路杯口阀。 */
            gpio_pd7 = 0U;
            gpio_pb6 = 0U;
            gpio_pb7 = 0U;
            gpio_pd4 = 0U;
            cup_act_step = 5U;
        }
        else if (cup_act_step == 5U && (HAL_GetTick() - pd10_release_tick) >= 500U)
        {
            /* 关阀后再等 100ms，回 (5,125,95,100)。 */
            Cup_SetTarget(5.0f, 125.0f, 95.0f, 100.0f);
            cup_act = CUP_ACT_NONE;
            cup_act_step = 0U;
        }
        return;
    }

    if (cup_act == CUP_ACT_PD13)
    {
        if (cup_act_step == 0U && Cup_AxisReached(ucup, 2U, 0.0f))
        {
            if (!pd13_prepare_done)
            {
                Cup_SetTarget(5.0f, 125.0f, 95.0f, 100.0f);
                pd13_prepare_pending = true;
            }
            cup_act_step = 1U;
        }
        else if (cup_act_step == 1U && pd13_prepare_pending)
        {
            if (Cup_Reached(5.0f, 125.0f, 95.0f, 100.0f))
            {
                pd13_prepare_pending = false;
                pd13_prepare_done = true;
            }
        }
        else if (cup_act_step == 1U && stp23l_state == 3U)
        {
            cup_act_step = 3U;
        }
        else if (cup_act_step == 2U && Cup_M3508InRange(835.0f, 845.0f))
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

    if (cup_act == CUP_ACT_PA11)
    {
        if (cup_act_step == 0U && Cup_AxisReached(ucup, 2U, 0.0f))
        {
            gpio_pd3 = 1U;
            cup_act_step = 1U;
        }
        else if (cup_act_step == 1U && Cup_Reached(5.0f, 125.0f, 95.0f, 100.0f))
            cup_act = CUP_ACT_NONE;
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

    if (PC3 != 0U)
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
        if (cup_release_wait)
        {
            /* PD14/PD15 第二次按下且 M3508 已回 0°：PD10 只作为归位触发，400ms 关阀、再 100ms 下发位姿。 */
            pd10_release_tick = HAL_GetTick();
            cup_act_step = 4U;
        }
        else
        {
            Cup_ResetAction();
            k0_press_step ^= 1U;

            /* 阀组划分：(pd7, pb7) 一组，(pb6, pd4) 一组。
               四个引脚全同电平 -> 先归到默认 (pd7,pb7)=(1,0)、(pb6,pd4)=(1,0)；
               否则按组处理：组内互补就整组翻转，组内同电平就不动。 */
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
        pa11_press_step = 0U;
        pa12_press_step = 0U;
        gpio_pd7 = 0U;
        gpio_pb6 = 0U;
        gpio_pb7 = 0U;
        gpio_pd4 = 0U;
        gpio_pd3 = 0U;
        suction_target[ucup][2U] = 0.0f;
        suction_target[dcup][2U] = 0.0f;
        Cup_SetTarget(5.0f, 125.0f, 95.0f, 100.0f);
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
        pa12_press_step = 0U;
        cup_act = CUP_ACT_PD13;
        pd13_press_step = pd13_first_press ? 1U : 0U;
        pa8_press_step = 0U;
        pa12_press_step = 0U;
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
            suction_target[dcup][2U] = 840.0f;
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
        pa12_press_step = 0U;
        gpio_pd3 = second_press ? 0U : 1U;
        suction_target[ucup][2U] = 0.0f;
        suction_target[dcup][2U] = second_press ? 0.0f : 300.0f;
        if (!second_press)
            Cup_SetTarget(335.0f, 830.0f, 95.0f, 100.0f);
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
        pa12_press_step = 0U;
        gpio_pd3 = second_press ? 0U : 1U;
        suction_target[ucup][2U] = 0.0f;
        suction_target[dcup][2U] = second_press ? 0.0f : 300.0f;
        if (!second_press)
            Cup_SetTarget(335.0f, 830.0f, 95.0f, 100.0f);
        k0_press_step = 0U;
        cup_act = CUP_ACT_PD15;
        cup_act_step = second_press ? 2U : 0U;
    }

    if ((pressed & (1U << 6U)) != 0U)
    {
        bool first_press = (pa8_press_step == 0U);
        pa8_press_step = first_press ? 1U : 0U;
        Cup_ResetAction();
        pd14_press_step = 0U;
        pd15_press_step = 0U;
        k0_press_step = 0U;
        pd13_press_step = 0U;
        pa12_press_step = 0U;
        cup_act = CUP_ACT_PA8;
        cup_act_step = first_press ? 0U : 2U;
        gpio_pd7 = 1U;
        gpio_pb6 = 1U;
        gpio_pb7 = 0U;
        gpio_pd4 = 0U;
        gpio_pd3 = first_press ? 0U : 1U;
        suction_target[ucup][2U] = first_press ? 0.0f : 78.0f;
        suction_target[dcup][2U] = first_press ? 0.0f : 840.0f;
        pa8_home_pose_pending = first_press;
        if (first_press)
        {
            Cup_SetTarget(5.0f, 125.0f, 95.0f, 100.0f);
        }
    }

    if ((pressed & (1U << 7U)) != 0U)
    {
        bool pa11_first_press = (pa11_press_step == 0U);
        pa11_press_step = pa11_first_press ? 1U : 0U;
        Cup_ResetAction();
        k0_press_step = pa11_first_press ? 1U : 0U;
        pa8_press_step = 0U;
        pa12_press_step = 0U;
        cup_act = CUP_ACT_PA11;
        cup_act_step = pa11_first_press ? 0U : 1U;
        if (pa11_first_press)
        {
            set_target_position(305.0f, 0.0f, 9.6f);
            gpio_pd7 = 0U;
            gpio_pb6 = 1U;
            gpio_pb7 = 0U;
            gpio_pd4 = 0U;
            gpio_pd3 = 0U;
            suction_target[ucup][2U] = 0.0f;
            suction_target[dcup][2U] = 300.0f;
            Cup_SetTarget(5.0f, 125.0f, 95.0f, 100.0f);
        }
        else
        {
            set_target_position(0.0f, 0.0f, 0.0f);
            gpio_pd7 = 0U;
            gpio_pb6 = 0U;
            gpio_pb7 = 0U;
            gpio_pd4 = 0U;
            gpio_pd3 = 0U;
            suction_target[ucup][2U] = 0.0f;
            suction_target[dcup][2U] = 0.0f;
            Cup_SetTarget(5.0f, 125.0f, 95.0f, 100.0f);
        }
    }

    if ((pressed & (1U << 8U)) != 0U)
    {
        bool pa12_first_press = (pa12_press_step == 0U);
        pa12_press_step = pa12_first_press ? 1U : 0U;
        Cup_ResetAction();
        pd14_press_step = 0U;
        pd15_press_step = 0U;
        k0_press_step = 0U;
        pd13_press_step = 0U;
        pa8_press_step = 0U;
        cup_act = CUP_ACT_PA12;
        cup_act_step = pa12_first_press ? 0U : 1U;
        if (pa12_first_press)
        {
            set_target_position(305.0f, 0.0f, 9.6f);
            gpio_pd7 = 0U;
            gpio_pb6 = 1U;
            gpio_pb7 = 0U;
            gpio_pd4 = 0U;
            gpio_pd3 = 0U;
            suction_target[ucup][2U] = 0.0f;
            suction_target[dcup][2U] = 840.0f;
            Cup_SetTarget(5.0f, 125.0f, 95.0f, 100.0f);
        }
        else
        {
            gpio_pd7 = 0U;
            gpio_pb6 = 0U;
            gpio_pb7 = 0U;
            gpio_pd4 = 0U;
            gpio_pd3 = 0U;
            suction_target[ucup][2U] = 0.0f;
            suction_target[dcup][2U] = 0.0f;
            Cup_SetTarget(5.0f, 125.0f, 95.0f, 100.0f);
        }
    }

    previous_keys = keys;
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

