#include "gravity.h"

#include <math.h>
#include <string.h>

#define BR_PI 3.14159265358979323846f

volatile float br_rarm_link_37_m = 0.36349999f;
volatile float br_rarm_link_6_m = 0.052842f;
volatile float br_rarm_link_21_5_m = 0.218115f;
volatile float br_rarm_link_8_m  = 0.15796783f;
volatile float br_baselink_offset_cm[3] = {0.0f, 2.978f, 6.65f};
volatile float br_kinematic_zero_ground_deg_table[2][4] =
{
    {20.31f, 153.53f, 188.12f, 201.34f},
    {23.12f, 152.50f, 187.09f, 198.17f}
};

static const volatile float *br_kinematic_zero_ground_deg(const br_gravity_model_t *model)
{
    return model == &br_gravity_models[1] ? br_kinematic_zero_ground_deg_table[1]
                                          : br_kinematic_zero_ground_deg_table[0];
}

volatile float br_com_37_m = 0.3;
volatile float br_com_6_m = 0.1f;
volatile float br_com_21_5_m = 0.11f;
volatile float br_com_8_m = 0.12f;

br_gravity_model_t br_gravity_models[2] =
{
    {0.0f, {0.45f, 0.3f, 0.4f, 0.73f}},
    {0.0f, {0.5f, 0.3f, 0.4f, 0.8f}}
};

static const float br_gravity_base[3] = {0.0f, -9.80665f, 0.0f};

typedef struct { float x; float y; } br_vec2_t;

typedef struct
{
    br_vec2_t joint[BR_GRAVITY_LINK_COUNT];
    br_vec2_t com[BR_GRAVITY_LINK_COUNT];
    br_vec2_t tool;
    float pitch_rad;
} br_pose_t;

float BR_NormalizeRadians(float angle)
{
    angle = fmodf(angle + BR_PI, 2.0f * BR_PI);
    if (angle < 0.0f)
        angle += 2.0f * BR_PI;
    return angle - BR_PI;
}

/* 左根部和肩部有外部传动，右根部的零点由驱动处理。 */
float BR_MotorToJointDeg(unsigned arm, arm_joint_t joint, float motor_rad)
{
    float deg = motor_rad * ARM_RAD_TO_DEG;
    if (joint == ARM_JOINT_ROOT && arm == 0U)
        return deg * 14.0f / 45.0f;
    if (joint == ARM_JOINT_SHOULDER)
        return deg * 20.0f / 36.0f;
    return deg;
}

float BR_JointToMotorDeg(unsigned arm, arm_joint_t joint, float degrees, float offset_rad)
{
    if (joint == ARM_JOINT_ROOT)
    {
        if (arm == 1U)
            return degrees;
        degrees = degrees * 45.0f / 14.0f;
    }
    else if (joint == ARM_JOINT_SHOULDER)
        degrees = degrees * 36.0f / 20.0f;
    return (degrees * ARM_DEG_TO_RAD - offset_rad) * ARM_RAD_TO_DEG;
}

float BR_JointToMotorTorque(arm_joint_t joint, float tau_nm)
{
    return joint == ARM_JOINT_SHOULDER ? tau_nm * (20.0f / 36.0f) : tau_nm;
}

float BR_StepPitchRad(float start_rad, float target_deg, float max_step_rad)
{
    const float target_rad = target_deg * ARM_DEG_TO_RAD;
    const float delta = remainderf(target_rad - start_rad, 360.0f * ARM_DEG_TO_RAD);
    return fabsf(delta) <= max_step_rad ? target_rad : start_rad + copysignf(max_step_rad, delta);
}

float BR_ArmToolPitchRad(const br_gravity_model_t *model, const float q[BR_ARM_DOF])
{
    return br_kinematic_zero_ground_deg(model)[3] * ARM_DEG_TO_RAD + q[1] - q[2] - q[3];
}

/* 每段只求一次正余弦，连杆端点与质心沿同一方向累加。 */
static bool br_pose(const br_gravity_model_t *model, const float q[BR_ARM_DOF], br_pose_t *pose)
{
    if (!model || !q)
        return false;
    for (unsigned i = 0; i < BR_ARM_DOF; ++i)
        if (!isfinite(q[i]))
            return false;

    const volatile float *zero = br_kinematic_zero_ground_deg(model);
    pose->pitch_rad = BR_ArmToolPitchRad(model, q);
    const float angle[] = {zero[0] * ARM_DEG_TO_RAD + q[1],
                           zero[1] * ARM_DEG_TO_RAD + q[1] - q[2],
                           zero[2] * ARM_DEG_TO_RAD + q[1] - q[2], pose->pitch_rad};
    const float length[] = {br_rarm_link_37_m, br_rarm_link_6_m, br_rarm_link_21_5_m, br_rarm_link_8_m};
    const float center[] = {br_com_37_m, br_com_6_m, br_com_21_5_m, br_com_8_m};
    br_vec2_t p = {0.0f, 0.0f};
    for (unsigned i = 0; i < BR_GRAVITY_LINK_COUNT; ++i)
    {
        const float x = cosf(angle[i]);
        const float y = sinf(angle[i]);
        pose->joint[i] = p;
        pose->com[i] = (br_vec2_t){p.x + center[i] * x, p.y + center[i] * y};
        p.x += length[i] * x;
        p.y += length[i] * y;
    }
    pose->tool = p;
    return true;
}

static void br_end_world_m(const br_gravity_model_t *model, const br_pose_t *pose, float yaw, float out[3])
{
    const float x = pose->tool.x;
    out[0] = (model == &br_gravity_models[1] ? x : -x) * sinf(yaw);
    out[1] = -x * cosf(yaw);
    out[2] = pose->tool.y;
}

bool BR_ForwardKinematics(const br_gravity_model_t *model, const float q[BR_ARM_DOF], float end_world_m[3])
{
    br_pose_t pose;
    if (!end_world_m || !br_pose(model, q, &pose))
        return false;
    br_end_world_m(model, &pose, q[0], end_world_m);
    return true;
}

static float br_wrap_deg(float angle_deg)
{
    while (angle_deg > 180.0f) angle_deg -= 360.0f;
    while (angle_deg < -180.0f) angle_deg += 360.0f;
    return angle_deg;
}

bool BR_InverseKinematics(const br_gravity_model_t *model,
                          const float target_world_m[3],
                          const float current_q[BR_ARM_DOF],
                          float q_target_deg[BR_ARM_DOF],
                          bool lock_tool_pitch, float tool_pitch_rad,
                          bool prefer_small_second_rs00)
{
    const float l1 = br_rarm_link_37_m;
    const float l2 = br_rarm_link_6_m;
    const float l3 = br_rarm_link_21_5_m;
    const float l4 = br_rarm_link_8_m;
    const volatile float *zero_ground_deg = br_kinematic_zero_ground_deg(model);
    const float a1_zero = zero_ground_deg[0] * ARM_DEG_TO_RAD;
    const float a2_zero = zero_ground_deg[1] * ARM_DEG_TO_RAD;
    const float a3_zero = zero_ground_deg[2] * ARM_DEG_TO_RAD;
    const float a4_zero = zero_ground_deg[3] * ARM_DEG_TO_RAD;
    const float pi = BR_PI;
    const float welded_x = l2 * cosf(a2_zero) + l3 * cosf(a3_zero);
    const float welded_y = l2 * sinf(a2_zero) + l3 * sinf(a3_zero);
    const float welded_length = sqrtf(welded_x * welded_x + welded_y * welded_y);
    const float welded_zero = atan2f(welded_y, welded_x);
    const float q0_weight = 4.0f;
    const float q1_weight = 4.0f;
    const float q2_weight = 1.0f;
    float radius, yaw;
    float best_cost = INFINITY;
    float best_q[BR_ARM_DOF] = {0.0f};
    float mirror_cost = INFINITY;
    float mirror_q[BR_ARM_DOF] = {0.0f};
    bool found = false;
    bool mirror_found = false;

    if (model == NULL || target_world_m == NULL || current_q == NULL ||
        q_target_deg == NULL ||
        (lock_tool_pitch && !isfinite(tool_pitch_rad)))
        return false;
    for (unsigned i = 0U; i < 3U; ++i)
        if (!isfinite(target_world_m[i])) return false;
    for (unsigned i = 0U; i < BR_ARM_DOF; ++i)
        if (!isfinite(current_q[i])) return false;

    radius = sqrtf(target_world_m[0] * target_world_m[0] +
                   target_world_m[1] * target_world_m[1]);
    if (radius > 1.0e-6f)
    {
        if (target_world_m[1] > 0.0f)
        {
            radius = -radius;
            yaw = model == &br_gravity_models[1]
                      ? atan2f(-target_world_m[0], target_world_m[1])
                      : atan2f(target_world_m[0], target_world_m[1]);
        }
        else
        {
            yaw = model == &br_gravity_models[1]
                      ? atan2f(target_world_m[0], -target_world_m[1])
                      : atan2f(-target_world_m[0], -target_world_m[1]);
        }
    }
    else
    {
        yaw = current_q[0];
    }
    float current_q_deg[BR_ARM_DOF];
    for (unsigned joint = 0; joint < BR_ARM_DOF; ++joint)
        current_q_deg[joint] = current_q[joint] * 180.0f / pi;
    const unsigned pitch_samples = lock_tool_pitch ? 1U : 720U;
    for (unsigned a4_step = 0U; a4_step < pitch_samples; ++a4_step)
    {
        const float a4 = lock_tool_pitch ? tool_pitch_rad : (float)a4_step * BR_PI / 360.0f;
        const float wrist_x = radius - l4 * cosf(a4);
        const float wrist_y = target_world_m[2] - l4 * sinf(a4);
        const float c2 = (wrist_x * wrist_x + wrist_y * wrist_y -
                          l1 * l1 - welded_length * welded_length) /
                         (2.0f * l1 * welded_length);
        if (c2 < -1.0f || c2 > 1.0f) continue;

        for (unsigned branch = 0U; branch < 2U; ++branch)
        {
            const float s2 = branch == 0U ? sqrtf(fmaxf(0.0f, 1.0f - c2 * c2))
                                          : -sqrtf(fmaxf(0.0f, 1.0f - c2 * c2));
            const float welded_angle = atan2f(s2, c2);
            const float a1 = atan2f(wrist_y, wrist_x) -
                             atan2f(welded_length * s2,
                                    l1 + welded_length * c2);
            const float q1_deg = (a1 - a1_zero) * 180.0f / pi;
            const float welded_absolute = a1 + welded_angle;
            const float q2_deg = q1_deg - (welded_absolute - welded_zero) * 180.0f / pi;
            const float q3_deg = (a4_zero + (a1 - a1_zero) -
                                  (q2_deg * ARM_DEG_TO_RAD) - a4) * 180.0f / pi;
            const float q1_wrapped = br_wrap_deg(q1_deg);
            const float q2_wrapped = br_wrap_deg(q2_deg);
            const float q3_wrapped = br_wrap_deg(q3_deg);
            const float q0_wrapped = br_wrap_deg(yaw * 180.0f / pi);
            if (target_world_m[1] > 0.0f && (q0_wrapped < -90.0f || q0_wrapped > 90.0f))
                continue;
            const float q0_norm = fabsf(q0_wrapped) / 180.0f;
            const float dq1 = br_wrap_deg(q1_wrapped - current_q_deg[1]);
            const float dq2 = br_wrap_deg(q2_wrapped - current_q_deg[2]);
            const float dq3 = br_wrap_deg(q3_wrapped - current_q_deg[3]);
            const float dq1_norm = dq1 / 180.0f;
            const float dq2_norm = dq2 / 180.0f;
            const float dq3_norm = dq3 / 180.0f;
            const float cost = q0_weight * q0_norm * q0_norm +
                               q1_weight * dq1_norm * dq1_norm +
                               q2_weight * dq2_norm * dq2_norm +
                               dq3_norm * dq3_norm;
            /* 逆解限定腕部在正负九十度内，电机行程限制由控制层处理。 */
            if (q3_wrapped < -90.0f || q3_wrapped > 90.0f)
                continue;
            const float candidate_q[BR_ARM_DOF] = {q0_wrapped, q1_wrapped, q2_wrapped, q3_wrapped, current_q_deg[4]};

            if (!found || cost < best_cost)
            {
                best_cost = cost;
                memcpy(best_q, candidate_q, sizeof(candidate_q));
                found = true;
            }

            /* 记录肘关节另一侧代价最低的解。 */
            const bool opposite_side = current_q_deg[2] == 0.0f
                                           ? q2_wrapped < 0.0f
                                           : q2_wrapped * current_q_deg[2] <= 0.0f;
            if (opposite_side && (!mirror_found || cost < mirror_cost))
            {
                mirror_cost = cost;
                memcpy(mirror_q, candidate_q, sizeof(candidate_q));
                mirror_found = true;
            }
        }
    }

    if (!found) return false;
    memcpy(q_target_deg, prefer_small_second_rs00 && mirror_found ? mirror_q : best_q, sizeof(best_q));
    return true;
}

bool BR_SolveRootIK(const br_gravity_model_t *model, const volatile float target_cm[3],
                    const float q_rad[BR_ARM_DOF], float target_deg[BR_ARM_DOF],
                    bool vertical, float pitch_rad, bool prefer_small)
{
    if (!target_cm)
        return false;
    float target_m[3];
    for (unsigned i = 0; i < 3U; ++i)
        target_m[i] = (target_cm[i] - br_baselink_offset_cm[i]) * 0.01f;
    return BR_InverseKinematics(model, target_m, q_rad, target_deg, vertical, pitch_rad, prefer_small);
}

static void br_joint_radians(const volatile float degrees[BR_ARM_DOF], float radians[BR_ARM_DOF])
{
    for (unsigned i = 0; i < BR_ARM_DOF; ++i)
        radians[i] = degrees[i] * ARM_DEG_TO_RAD;
}

bool BR_IsTargetReachable(const br_gravity_model_t *model, const volatile float target_cm[3],
                          const volatile float q_deg[BR_ARM_DOF], float pitch_deg, bool prefer_small)
{
    if (!q_deg)
        return false;
    float q[BR_ARM_DOF], solution[BR_ARM_DOF];
    br_joint_radians(q_deg, q);
    return BR_SolveRootIK(model, target_cm, q, solution, true, pitch_deg * ARM_DEG_TO_RAD, prefer_small);
}

static float br_torque(br_vec2_t origin, br_vec2_t center, float mass, const float gravity[3])
{
    const float rx = center.x - origin.x;
    const float ry = center.y - origin.y;
    return -mass * (rx * gravity[1] - ry * gravity[0]);
}

static bool br_gravity(const br_gravity_model_t *model, const br_pose_t *pose, bool grip,
                       float tau[BR_ARM_DOF], float *potential_j)
{
    if (!isfinite(model->payload_mass_kg))
        return false;
    const float *link_mass_kg = model->link_mass_kg;
    for (unsigned i = 0; i < BR_GRAVITY_LINK_COUNT; ++i)
        if (!isfinite(link_mass_kg[i]))
            return false;
    tau[1] = br_torque(pose->joint[0], pose->com[0], link_mass_kg[0], br_gravity_base) +
             br_torque(pose->joint[0], pose->com[1], link_mass_kg[1], br_gravity_base) +
             br_torque(pose->joint[0], pose->com[2], link_mass_kg[2], br_gravity_base) +
             br_torque(pose->joint[0], pose->com[3], link_mass_kg[3], br_gravity_base);
    tau[2] = br_torque(pose->joint[1], pose->com[1], link_mass_kg[1], br_gravity_base) +
             br_torque(pose->joint[1], pose->com[2], link_mass_kg[2], br_gravity_base) +
             br_torque(pose->joint[1], pose->com[3], link_mass_kg[3], br_gravity_base);
    tau[3] = br_torque(pose->joint[3], pose->com[3], link_mass_kg[3], br_gravity_base);
    if (grip && model->payload_mass_kg > 0.0f)
    {
        tau[1] += br_torque(pose->joint[0], pose->tool, model->payload_mass_kg, br_gravity_base);
        tau[2] += br_torque(pose->joint[1], pose->tool, model->payload_mass_kg, br_gravity_base);
        tau[3] += br_torque(pose->joint[3], pose->tool, model->payload_mass_kg, br_gravity_base);
    }
    tau[2] = -tau[2];
    tau[3] = -tau[3];
    tau[0] = 0.0f;
    tau[4] = 0.0f;
    if (potential_j != NULL)
    {
        *potential_j = 0.0f;
        for (unsigned i = 0U; i < 4U; ++i)
            *potential_j -= link_mass_kg[i] * br_gravity_base[1] * pose->com[i].y;
        if (grip) *potential_j -= model->payload_mass_kg * br_gravity_base[1] * pose->tool.y;
    }
    for (unsigned i = 0U; i < BR_ARM_DOF; ++i)
        if (!isfinite(tau[i])) return false;
    return true;
}

bool BR_GravityEvaluate(const br_gravity_model_t *model, const float q[BR_ARM_DOF], bool grip,
                        float tau[BR_ARM_DOF], float *potential_j)
{
    br_pose_t pose;
    return tau && br_pose(model, q, &pose) && br_gravity(model, &pose, grip, tau, potential_j);
}

void BR_EvaluateArm(const br_gravity_model_t *model, const float q_deg[BR_ARM_DOF], bool grip,
                    br_arm_state_t *state)
{
    if (!state)
        return;
    memset(state, 0, sizeof(*state));
    if (!q_deg)
        return;
    br_joint_radians(q_deg, state->q_rad);
    br_pose_t pose;
    if (!br_pose(model, state->q_rad, &pose))
        return;
    float end_m[3];
    br_end_world_m(model, &pose, state->q_rad[0], end_m);
    for (unsigned i = 0; i < 3U; ++i)
        state->end_root_cm[i] = end_m[i] * 100.0f + br_baselink_offset_cm[i];
    state->pitch_rad = pose.pitch_rad;
    state->pose_valid = true;
    state->gravity_valid = br_gravity(model, &pose, grip, state->tau_nm, NULL);
    if (!state->gravity_valid)
        memset(state->tau_nm, 0, sizeof(state->tau_nm));
}
