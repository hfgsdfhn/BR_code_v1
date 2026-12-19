
#ifndef BR_CUP_CONFIG_H
#define BR_CUP_CONFIG_H /* 该宏的机构控制配置 */

#define BR_M2006_UPPER_CUP_ID2_MAX_DEG 620.0f /* M2006 上层杯 ID2 最大角度限制 */
#define BR_M2006_LOWER_CUP_ID2_MAX_DEG 880.0f /* M2006 下层杯 ID2 最大角度限制 */

#define BR_M2006_UPPER_CUP_STP23L_MAX_DEG 610.0f /* M2006_UPPER_CUP_STP23L 最大角度限制 */
#define BR_M2006_LOWER_CUP_STP23L_MAX_DEG 880.0f /* M2006_LOWER_CUP_STP23L 最大角度限制 */
#define BR_M2006_CUP_ID3_MAX_DEG 190.0f /* M2006 杯口 ID3 最大角度限制 */

#define BR_M2006_CUP0_TRAJECTORY_TIME_S 0.0f /* M2006 杯口0 轨迹规划时间 */
#define BR_M2006_CUP0_USE_QUINTIC 0U /* M2006 杯口0 是否启用五次轨迹 */
#define BR_M2006_CUP1_TRAJECTORY_TIME_S 0.7f /* M2006 杯口1 轨迹规划时间 */
#define BR_M2006_CUP1_ROTATION_TRAJECTORY_TIME_S 1.5f /* M2006 杯口1 旋转轨迹规划时间 */
#define BR_M2006_CUP1_USE_QUINTIC 1U /* M2006 杯口1 是否启用五次轨迹 */
#define BR_EL05_UCUP_TRAJECTORY_TIME_S 0.5f /* EL05 上杯机构 轨迹规划时间 */
#define BR_EL05_UCUP_ROTATION_TRAJECTORY_TIME_S 1.0f /* EL05 上杯机构旋转轨迹规划时间 */
#define BR_EL05_UCUP_USE_QUINTIC 1U /* EL05 上杯机构 是否启用五次轨迹 */
#define BR_EL05_UCUP_TRAJECTORY_MAX_ACCEL_RAD_S2 45.0f /* EL05 上杯机构 轨迹最大加速度 */
#define BR_J4310_UCUP_TRAJECTORY_TIME_S 0.5f /* J4310 上杯机构 轨迹规划时间 */
#define BR_AUX_M3508_TRAJECTORY_TIME_S 0.7f /* 辅助 M3508 轨迹规划时间 */

#define BR_M2006_SPEED_RAMP_ACCEL_RAD_S2 20.0f /* M2006 速度斜坡加速度 */
#define BR_M2006_CUP0_TRAJECTORY_MAX_SPEED_RAD_S 20.35987756f /* M2006 杯口0 轨迹最大速度 */
#define BR_M2006_CUP0_TRAJECTORY_MAX_ACCEL_RAD_S2 20.0f /* M2006 杯口0 轨迹最大加速度 */
#define BR_M2006_CUP1_TRAJECTORY_MAX_SPEED_RAD_S 52.35987756f /* M2006 杯口1 轨迹最大速度 */
#define BR_M2006_CUP1_TRAJECTORY_MAX_ACCEL_RAD_S2 50.0f /* M2006 杯口1 轨迹最大加速度 */

#define BR_M2006_CUP0_POSITION_KP 70.247779608f /* M2006_CUP0 位置环 KP */
#define BR_M2006_CUP0_POSITION_KI 100.359877560f /* M2006_CUP0 位置环 KI */
#define BR_M2006_CUP0_POSITION_KD 0.0f /* M2006_CUP0 位置环 KD */
#define BR_M2006_CUP0_SPEED_KP 2.0f /* M2006_CUP0 速度环 KP */
#define BR_M2006_CUP0_SPEED_KI 10.0f /* M2006_CUP0 速度环 KI */
#define BR_M2006_CUP0_SPEED_KD 0.0f /* M2006_CUP0 速度环 KD */

#define BR_M2006_CUP1_POSITION_KP 70.247779608f /* M2006_CUP1 位置环 KP */
#define BR_M2006_CUP1_POSITION_KI 100.359877560f /* M2006_CUP1 位置环 KI */
#define BR_M2006_CUP1_POSITION_KD 0.0f /* M2006_CUP1 位置环 KD */
#define BR_M2006_CUP1_SPEED_KP 2.0f /* M2006_CUP1 速度环 KP */
#define BR_M2006_CUP1_SPEED_KI 10.0f /* M2006_CUP1 速度环 KI */
#define BR_M2006_CUP1_SPEED_KD 0.0f /* M2006_CUP1 速度环 KD */

#define BR_J4310_UCUP_MIT_KP 200.0f /* J4310 上杯机构 MIT KP 增益 */
#define BR_J4310_UCUP_MIT_KD 1.0f /* J4310 上杯机构 MIT KD 增益 */
#define BR_EL05_UCUP_MIT_KP 200.0f /* EL05 上杯机构 MIT KP 增益 */
#define BR_EL05_UCUP_MIT_KD 1.0f /* EL05 上杯机构 MIT KD 增益 */

typedef enum
{
    CUP_PREPARE = 0U, /* 流程准备阶段 */
    CUP_LFIRST_CATCH, /* 抓取动作阶段 */
    CUP_LFIRST_PLACE, /* 放置动作阶段 */
    CUP_LSECOND_CATCH, /* 抓取动作阶段 */
    CUP_LSECOND_PLACE, /* 放置动作阶段 */
    CUP_LTHIRD_CATCH, /* 抓取动作阶段 */
    CUP_LTHIRD_PLACE, /* 放置动作阶段 */
    CUP_RFIRST_CATCH, /* 抓取动作阶段 */
    CUP_RFIRST_PLACE, /* 放置动作阶段 */
    CUP_RSECOND_CATCH, /* 抓取动作阶段 */
    CUP_RSECOND_PLACE, /* 放置动作阶段 */
    CUP_RTHIRD_CATCH, /* 抓取动作阶段 */
    CUP_RTHIRD_PLACE, /* 放置动作阶段 */
    CUP_END /* 流程完成状态 */
} cup_act_t;


extern volatile float br_el05_ucup_mit_kp; /* 对应执行器 PID 控制增益 */
extern volatile float br_el05_ucup_mit_kd; /* 对应执行器 PID 控制增益 */

extern volatile float br_j4310_ucup_mit_kp; /* 对应执行器 PID 控制增益 */
extern volatile float br_j4310_ucup_mit_kd; /* 对应执行器 PID 控制增益 */
extern volatile float br_j4310_ucup_trajectory_time_s; /* 执行器轨迹规划时间 */

extern volatile float br_m2006_cup0_position_kp; /* 对应执行器 PID 控制增益 */
extern volatile float br_m2006_cup0_position_ki; /* 对应执行器 PID 控制增益 */
extern volatile float br_m2006_cup0_position_kd; /* 对应执行器 PID 控制增益 */
extern volatile float br_m2006_cup0_speed_kp; /* 执行器速度参数 */
extern volatile float br_m2006_cup0_speed_ki; /* 执行器速度参数 */
extern volatile float br_m2006_cup0_speed_kd; /* 执行器速度参数 */

extern volatile float br_m2006_cup1_position_kp; /* 对应执行器 PID 控制增益 */
extern volatile float br_m2006_cup1_position_ki; /* 对应执行器 PID 控制增益 */
extern volatile float br_m2006_cup1_position_kd; /* 对应执行器 PID 控制增益 */
extern volatile float br_m2006_cup1_speed_kp; /* 执行器速度参数 */
extern volatile float br_m2006_cup1_speed_ki; /* 执行器速度参数 */
extern volatile float br_m2006_cup1_speed_kd; /* 执行器速度参数 */

#endif
