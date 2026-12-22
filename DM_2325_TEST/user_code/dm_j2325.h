#ifndef DM_J2325_H
#define DM_J2325_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    DM_OK = 0,
    DM_ERR_PARAM = -1,
    DM_ERR_CAN_TX = -2,
} dm_err_t;

typedef enum {
    DM_STATE_DISABLED   = 0x0,
    DM_STATE_ENABLED    = 0x1,
    DM_STATE_SENSOR_ERR = 0x5,
    DM_STATE_PARAM_ERR  = 0x6,
    DM_STATE_OVERVOLT   = 0x8,
    DM_STATE_UNDERVOLT  = 0x9,
    DM_STATE_OVERCURR   = 0xA,
    DM_STATE_MOS_OT     = 0xB,
    DM_STATE_COIL_OT    = 0xC,
    DM_STATE_COMM_LOST  = 0xD,
    DM_STATE_OVERLOAD   = 0xE,
} dm_state_t;

typedef enum {
    DM_MODE_MIT     = 1,
    DM_MODE_POS_VEL = 2,
    DM_MODE_VEL     = 3,
} dm_ctrl_mode_t;

/* 寄存器地址（手册第 6 小节） */
#define DM_REG_UV_VALUE   0x00
#define DM_REG_KT_VALUE   0x01
#define DM_REG_OT_VALUE   0x02
#define DM_REG_OC_VALUE   0x03
#define DM_REG_ACC        0x04
#define DM_REG_DEC        0x05
#define DM_REG_MAX_SPD    0x06
#define DM_REG_MST_ID     0x07
#define DM_REG_ESC_ID     0x08
#define DM_REG_TIMEOUT    0x09
#define DM_REG_CTRL_MODE  0x0A
#define DM_REG_PMAX       0x15
#define DM_REG_VMAX       0x16
#define DM_REG_TMAX       0x17
#define DM_REG_I_BW       0x18
#define DM_REG_KP_ASR     0x19
#define DM_REG_KI_ASR     0x1A
#define DM_REG_KP_APR     0x1B
#define DM_REG_KI_APR     0x1C
#define DM_REG_CAN_BR     0x23

typedef struct {
    uint16_t can_id;       /* 本机 CAN ID（ESC_ID，0~0x7FF） */
    uint8_t  err;
    float    pos_rad;      /* 输出轴位置 rad（减速后） */
    float    vel_rad_s;    /* 输出轴速度 rad/s（减速后） */
    float    torque_nm;    /* 输出轴扭矩 Nm（减速后） */
    float    t_mos;        /* 驱动 MOS 平均温度 ℃ */
    float    t_rotor;      /* 电机线圈平均温度 ℃ */
    uint32_t rx_time_ms;
} dm_feedback_t;

typedef struct {
    float p_min, p_max;
    float v_min, v_max;
    float t_min, t_max;
    float kp_max;
    float kd_max;
} dm_mit_range_t;

typedef struct {
    uint16_t can_id;
    uint16_t master_id;
    dm_ctrl_mode_t cur_mode;   /* 当前控制模式，dm_init 默认 MIT */
    dm_mit_range_t range;
    dm_feedback_t fb;
    bool     fb_valid;
    int (*can_tx)(uint32_t std_id, const uint8_t data[8], uint8_t len, void *ctx);
    void *ctx;
} dm_motor_t;

dm_err_t dm_init(dm_motor_t *m, uint16_t can_id, uint16_t master_id,
                 int (*can_tx)(uint32_t, const uint8_t[8], uint8_t, void *),
                 void *ctx);

void dm_set_mit_range(dm_motor_t *m,
                      float p_min, float p_max,
                      float v_min, float v_max,
                      float t_min, float t_max);

/* 仅记录本地模式，不写驱动器寄存器 */
void dm_set_mode(dm_motor_t *m, dm_ctrl_mode_t mode);

/* 切换驱动器模式（写 CTRL_MODE 寄存器并同步本地 cur_mode） */
dm_err_t dm_switch_mode(dm_motor_t *m, dm_ctrl_mode_t mode);

dm_err_t dm_mit_control(dm_motor_t *m,
                        float p_des, float v_des,
                        float kp, float kd, float t_ff);

dm_err_t dm_pos_vel_control(dm_motor_t *m, float p_des, float v_des);
dm_err_t dm_vel_control(dm_motor_t *m, float v_des);

dm_err_t dm_write_reg(dm_motor_t *m, uint8_t rid, uint32_t val);
dm_err_t dm_write_reg_f32(dm_motor_t *m, uint8_t rid, float val);
dm_err_t dm_save_params(dm_motor_t *m);

/* 使能/失能：按 cur_mode 选择帧 ID，数据固定 ...FC / ...FD */
dm_err_t dm_enable(dm_motor_t *m);
dm_err_t dm_disable(dm_motor_t *m);

bool dm_parse_feedback(dm_motor_t *m, uint32_t std_id,
                       const uint8_t data[8], uint8_t len,
                       uint32_t now_ms);

static inline bool dm_is_enabled(const dm_motor_t *m) {
    return m->fb_valid && m->fb.err == DM_STATE_ENABLED;
}
static inline bool dm_has_error(const dm_motor_t *m) {
    return m->fb_valid &&
           m->fb.err != DM_STATE_DISABLED &&
           m->fb.err != DM_STATE_ENABLED;
}

#ifdef __cplusplus
}
#endif

#endif