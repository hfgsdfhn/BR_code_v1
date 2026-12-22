#include "dm_j2325.h"
#include <string.h>

static inline void put_f32_le(uint8_t *p, float f) {
    uint32_t u;
    memcpy(&u, &f, 4);
    p[0] = (uint8_t)(u & 0xFF);
    p[1] = (uint8_t)((u >> 8) & 0xFF);
    p[2] = (uint8_t)((u >> 16) & 0xFF);
    p[3] = (uint8_t)((u >> 24) & 0xFF);
}

static inline float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static uint16_t float_to_uint(float x, float xmin, float xmax, uint8_t bits) {
    float span = xmax - xmin;
    if (span <= 0.0f) return 0;
    float norm = (x - xmin) / span;
    norm = clampf(norm, 0.0f, 1.0f);
    return (uint16_t)(norm * (float)((1u << bits) - 1u) + 0.5f);
}

static float uint_to_float(uint16_t v, float xmin, float xmax, uint8_t bits) {
    float scale = (float)((1u << bits) - 1u);
    return (float)v / scale * (xmax - xmin) + xmin;
}

dm_err_t dm_init(dm_motor_t *m, uint16_t can_id, uint16_t master_id,
                 int (*can_tx)(uint32_t, const uint8_t[8], uint8_t, void *),
                 void *ctx) {
    if (!m || !can_tx) return DM_ERR_PARAM;
    memset(m, 0, sizeof(*m));
    m->can_id    = can_id;
    m->master_id = master_id;
    m->can_tx    = can_tx;
    m->ctx       = ctx;
    m->cur_mode  = DM_MODE_MIT;

    /* DM-S2325-1EC 合理默认范围（峰值扭矩 5Nm、空载最大 560rpm≈58.6rad/s）。
     * MIT 模式反馈解析依赖同一组 range，必须与驱动器 P_MAX/V_MAX/T_MAX
     * （寄存器 0x15~0x17）完全一致，否则位置/速度/扭矩反算全错。 */
    m->range.p_min = -12.5f;  m->range.p_max = 12.5f;
    m->range.v_min = -60.0f;  m->range.v_max = 60.0f;
    m->range.t_min = -5.0f;   m->range.t_max = 5.0f;
    m->range.kp_max = 500.0f;
    m->range.kd_max = 5.0f;
    return DM_OK;
}

/* 按模式计算控制帧 ID */
static uint32_t dm_ctrl_frame_id(const dm_motor_t *m) {
    switch (m->cur_mode) {
    case DM_MODE_POS_VEL: return 0x100u + (uint32_t)m->can_id;
    case DM_MODE_VEL:     return 0x200u + (uint32_t)m->can_id;
    case DM_MODE_MIT:
    default:              return (uint32_t)m->can_id;
    }
}

dm_err_t dm_write_reg(dm_motor_t *m, uint8_t rid, uint32_t val) {
    if (!m || !m->can_tx) return DM_ERR_PARAM;
    uint8_t d[8];
    d[0] = (uint8_t)(m->can_id & 0xFF);
    d[1] = (uint8_t)((m->can_id >> 8) & 0xFF);
    d[2] = 0x55;
    d[3] = rid;
    d[4] = (uint8_t)(val & 0xFF);
    d[5] = (uint8_t)((val >> 8) & 0xFF);
    d[6] = (uint8_t)((val >> 16) & 0xFF);
    d[7] = (uint8_t)((val >> 24) & 0xFF);
    int rc = m->can_tx(0x7FFu, d, 8, m->ctx);
    return rc == 0 ? DM_OK : DM_ERR_CAN_TX;
}

dm_err_t dm_write_reg_f32(dm_motor_t *m, uint8_t rid, float val) {
    uint32_t u;
    memcpy(&u, &val, 4);
    return dm_write_reg(m, rid, u);
}

dm_err_t dm_save_params(dm_motor_t *m) {
    if (!m || !m->can_tx) return DM_ERR_PARAM;
    uint8_t d[8] = {0};
    d[0] = (uint8_t)(m->can_id & 0xFF);
    d[1] = (uint8_t)((m->can_id >> 8) & 0xFF);
    d[2] = 0xAA;
    d[3] = 0x00;
    int rc = m->can_tx(0x7FFu, d, 4, m->ctx);
    return rc == 0 ? DM_OK : DM_ERR_CAN_TX;
}

void dm_set_mode(dm_motor_t *m, dm_ctrl_mode_t mode) {
    if (!m) return;
    m->cur_mode = mode;
}

dm_err_t dm_switch_mode(dm_motor_t *m, dm_ctrl_mode_t mode) {
    dm_err_t e = dm_write_reg(m, DM_REG_CTRL_MODE, (uint32_t)mode);
    if (e == DM_OK) m->cur_mode = mode;
    return e;
}

dm_err_t dm_enable(dm_motor_t *m) {
    if (!m || !m->can_tx) return DM_ERR_PARAM;
    uint8_t d[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFC};
    int rc = m->can_tx(dm_ctrl_frame_id(m), d, 8, m->ctx);
    return rc == 0 ? DM_OK : DM_ERR_CAN_TX;
}

dm_err_t dm_disable(dm_motor_t *m) {
    if (!m || !m->can_tx) return DM_ERR_PARAM;
    uint8_t d[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFD};
    int rc = m->can_tx(dm_ctrl_frame_id(m), d, 8, m->ctx);
    return rc == 0 ? DM_OK : DM_ERR_CAN_TX;
}

void dm_set_mit_range(dm_motor_t *m,
                      float p_min, float p_max,
                      float v_min, float v_max,
                      float t_min, float t_max) {
    if (!m) return;
    m->range.p_min = p_min; m->range.p_max = p_max;
    m->range.v_min = v_min; m->range.v_max = v_max;
    m->range.t_min = t_min; m->range.t_max = t_max;
}

dm_err_t dm_mit_control(dm_motor_t *m,
                        float p_des, float v_des,
                        float kp, float kd, float t_ff) {
    if (!m || !m->can_tx) return DM_ERR_PARAM;

    p_des = clampf(p_des, m->range.p_min, m->range.p_max);
    v_des = clampf(v_des, m->range.v_min, m->range.v_max);
    t_ff  = clampf(t_ff,  m->range.t_min, m->range.t_max);
    kp    = clampf(kp,    0.0f, m->range.kp_max);
    kd    = clampf(kd,    0.0f, m->range.kd_max);

    uint16_t p_u  = float_to_uint(p_des, m->range.p_min, m->range.p_max, 16);
    uint16_t v_u  = float_to_uint(v_des, m->range.v_min, m->range.v_max, 12);
    uint16_t kp_u = float_to_uint(kp,    0.0f, m->range.kp_max, 12);
    uint16_t kd_u = float_to_uint(kd,    0.0f, m->range.kd_max, 12);
    uint16_t t_u  = float_to_uint(t_ff,  m->range.t_min, m->range.t_max, 12);

    uint8_t d[8];
    d[0] = (uint8_t)(p_u >> 8);
    d[1] = (uint8_t)(p_u & 0xFF);
    d[2] = (uint8_t)(v_u >> 4);
    d[3] = (uint8_t)(((v_u & 0x0F) << 4) | (kp_u >> 8));
    d[4] = (uint8_t)(kp_u & 0xFF);
    d[5] = (uint8_t)(kd_u >> 4);
    d[6] = (uint8_t)(((kd_u & 0x0F) << 4) | (t_u >> 8));
    d[7] = (uint8_t)(t_u & 0xFF);

    int rc = m->can_tx((uint32_t)m->can_id, d, 8, m->ctx);
    return rc == 0 ? DM_OK : DM_ERR_CAN_TX;
}

dm_err_t dm_pos_vel_control(dm_motor_t *m, float p_des, float v_des) {
    if (!m || !m->can_tx) return DM_ERR_PARAM;
    uint8_t d[8];
    put_f32_le(&d[0], p_des);
    put_f32_le(&d[4], v_des);
    uint32_t id = 0x100u + (uint32_t)m->can_id;
    int rc = m->can_tx(id, d, 8, m->ctx);
    return rc == 0 ? DM_OK : DM_ERR_CAN_TX;
}

dm_err_t dm_vel_control(dm_motor_t *m, float v_des) {
    if (!m || !m->can_tx) return DM_ERR_PARAM;
    uint8_t d[8] = {0};
    put_f32_le(&d[0], v_des);
    uint32_t id = 0x200u + (uint32_t)m->can_id;
    int rc = m->can_tx(id, d, 4, m->ctx);   /* 速度模式帧长 4 */
    return rc == 0 ? DM_OK : DM_ERR_CAN_TX;
}

bool dm_parse_feedback(dm_motor_t *m, uint32_t std_id,
                       const uint8_t data[8], uint8_t len,
                       uint32_t now_ms) {
    if (!m || !data || len < 8) return false;

    /* 反馈帧 ID 即 Master ID */
    if ((std_id & 0x7FFu) != (uint32_t)(m->master_id & 0x7FFu)) return false;

    uint8_t d0 = data[0];
    uint8_t err = (uint8_t)((d0 >> 4) & 0x0F);
    uint8_t id4 = (uint8_t)(d0 & 0x0F);

    /* 多电机共用同一 Master ID 时，用低 4 位区分来源 */
    if (id4 != (uint8_t)(m->can_id & 0x0Fu)) return false;

    uint16_t pos_u = ((uint16_t)data[1] << 8) | data[2];
    uint16_t vel_u = ((uint16_t)data[3] << 4) | ((uint16_t)(data[4] >> 4) & 0x0F);
    uint16_t t_u   = ((uint16_t)(data[4] & 0x0F) << 8) | data[5];

    m->fb.can_id     = m->can_id;
    m->fb.err        = err;
    m->fb.pos_rad    = uint_to_float(pos_u, m->range.p_min, m->range.p_max, 16);
    m->fb.vel_rad_s  = uint_to_float(vel_u, m->range.v_min, m->range.v_max, 12);
    m->fb.torque_nm  = uint_to_float(t_u,   m->range.t_min, m->range.t_max, 12);
    m->fb.t_mos      = (float)data[6];
    m->fb.t_rotor    = (float)data[7];
    m->fb.rx_time_ms = now_ms;
    m->fb_valid      = true;
    return true;
}