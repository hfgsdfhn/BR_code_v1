#ifndef BR_GRAVITY_H
#define BR_GRAVITY_H

#include <stdbool.h>
#include <stdint.h>

#define BR_ARM_DOF 5U
#define BR_GRAVITY_LINK_COUNT 4U

#define ARM_DEG_TO_RAD 0.017453292519943295f
#define ARM_RAD_TO_DEG 57.29577951308232f

typedef enum
{
    ARM_JOINT_ROOT /* 根部关节 */,
    ARM_JOINT_SHOULDER /* 肩部关节 */,
    ARM_JOINT_ELBOW /* 肘部关节 */,
    ARM_JOINT_WRIST /* 腕部关节 */,
    ARM_JOINT_ROTATION /* 旋转关节 */
} arm_joint_t;

typedef struct
{
    /* 仅在抓取负载时叠加末端负载力矩。 */
    float payload_mass_kg;
    /* 左右臂独立标定的连杆质量，单位为千克。 */
    float link_mass_kg[BR_GRAVITY_LINK_COUNT];
} br_gravity_model_t;

extern br_gravity_model_t br_gravity_models[2];

extern volatile float br_rarm_link_37_m;
extern volatile float br_rarm_link_6_m;
extern volatile float br_rarm_link_21_5_m;
extern volatile float br_rarm_link_8_m;

/* 根部电机坐标原点相对肩部转轴坐标原点的偏置，单位为厘米。 */
extern volatile float br_baselink_offset_cm[3];

bool BR_GravityEvaluate(const br_gravity_model_t *model,
                        const float q[BR_ARM_DOF],
                        bool grip,
                        float tau[BR_ARM_DOF],
                        float *potential_j);

bool BR_ForwardKinematics(const br_gravity_model_t *model,
                          const float q[BR_ARM_DOF],
                          float end_world_m[3]);

float BR_ArmToolPitchRad(const br_gravity_model_t *model, const float q[BR_ARM_DOF]);

/* 目标以肩部转轴为原点，沿世界坐标轴表示，单位为米。 */
bool BR_InverseKinematics(const br_gravity_model_t *model,
                          const float target_world_m[3],
                          const float current_q[BR_ARM_DOF],
                          float q_target_deg[BR_ARM_DOF],
                          bool lock_tool_pitch, float tool_pitch_rad,
                          bool prefer_small_second_rs00);

/* 同一帧关节反馈对应的位姿与重力补偿，各自保留有效标志。 */
typedef struct
{
    float q_rad[BR_ARM_DOF];
    float end_root_cm[3];
    float pitch_rad;
    float tau_nm[BR_ARM_DOF];
    bool pose_valid;
    bool gravity_valid;
} br_arm_state_t;

void BR_EvaluateArm(const br_gravity_model_t *model, const float q_deg[BR_ARM_DOF], bool grip,
                    br_arm_state_t *state);
/* 根部坐标以厘米表示，逆解输出为关节角度。 */
bool BR_SolveRootIK(const br_gravity_model_t *model, const volatile float target_cm[3],
                    const float q_rad[BR_ARM_DOF], float target_deg[BR_ARM_DOF],
                    bool vertical, float pitch_rad, bool prefer_small);
bool BR_IsTargetReachable(const br_gravity_model_t *model, const volatile float target_cm[3],
                          const volatile float q_deg[BR_ARM_DOF], float pitch_deg, bool prefer_small);
float BR_StepPitchRad(float start_rad, float target_deg, float max_step_rad);
float BR_NormalizeRadians(float angle);
float BR_MotorToJointDeg(unsigned arm, arm_joint_t joint, float motor_rad);
float BR_JointToMotorDeg(unsigned arm, arm_joint_t joint, float degrees, float offset_rad);
float BR_JointToMotorTorque(arm_joint_t joint, float tau_nm);
#endif
