
#ifndef BR_ARM_CONFIG_H
#define BR_ARM_CONFIG_H
#include "../../Driver/Motor/DM_J4310/j4310.h"
#include "../../Driver/Motor/RS_00/rs00.h"
#include "../../Driver/Motor/RS_01/rs01.h"
#include "../../Driver/Motor/RS_05/rs05.h"

#define ARM_JOINT_COUNT 5U

static const float arm_joint_min_deg[2][ARM_JOINT_COUNT] =
{
    {-100.0f, 0.0f, 0.0f, -90.0f, -90.0f},
    {-100.0f, 0.0f, 0.0f, -90.0f, -90.0f}
};

static const float arm_joint_max_deg[2][ARM_JOINT_COUNT] =
{
    {100.0f, 160.0f, 120.0f, 180.0f, 180.0f},
    {100.0f, 160.0f, 120.0f, 180.0f, 180.0f}
};

#define BR_ROOT_M2006_TRAJECTORY_TIME_S 0.0f
#define BR_ROOT_RS01_TRAJECTORY_TIME_S 0.5f
#define BR_BIG_ARM_RS00_TRAJECTORY_TIME_S 1.5f
#define BR_SMALL_ARM_RS00_TRAJECTORY_TIME_S 1.0f
#define BR_J4310_TRAJECTORY_TIME_S 0.5f
#define BR_RS05_TRAJECTORY_TIME_S 0.0f

#define BR_ROOT_RS01_KP 500.0f
#define BR_ROOT_RS01_KD 5.0f
#define BR_SHOULDER_KP 200.0f
#define BR_SHOULDER_KD 5.0f
#define BR_ELBOW_KP 200.0f
#define BR_ELBOW_KD 5.0f
#define BR_WRIST_KP 60.0f
#define BR_WRIST_KD 1.5f
#define BR_ROTATION_KP 100.0f
#define BR_ROTATION_KD 5.0f
#define BR_ROOT_M2006_POSITION_KP 100.247779608f
#define BR_ROOT_M2006_POSITION_KI 100.359877560f
#define BR_ROOT_M2006_POSITION_KD 0.5f
#define BR_ROOT_M2006_SPEED_KP 3.0f
#define BR_ROOT_M2006_SPEED_KI 5.0f
#define BR_ROOT_M2006_SPEED_KD 0.001f

typedef enum
{
    ARM_PREPARE = 0U,
    ARM_LFIRST_CATCH,
    ARM_LFIRST_PLACE,
    ARM_LSECOND_CATCH,
    ARM_LSECOND_PLACE,
    ARM_LTHIRD_CATCH,
    ARM_LTHIRD_PLACE,
    ARM_RFIRST_CATCH,
    ARM_RFIRST_PLACE,
    ARM_RSECOND_CATCH,
    ARM_RSECOND_PLACE,
    ARM_RTHIRD_CATCH,
    ARM_RTHIRD_PLACE,
    ARM_END
} Arm_act_t;

extern volatile float br_root_m2006_trajectory_time_s;
extern volatile float br_root_rs01_trajectory_time_s;
extern volatile float br_big_arm_rs00_trajectory_time_s;
extern volatile float br_small_arm_rs00_trajectory_time_s;
extern volatile float br_j4310_trajectory_time_s;
extern volatile float br_rs05_trajectory_time_s;
extern volatile float br_shoulder_kp;
extern volatile float br_shoulder_kd;
extern volatile float br_elbow_kp;
extern volatile float br_elbow_kd;
extern volatile float br_wrist_kp;
extern volatile float br_wrist_kd;
extern volatile float br_rotation_kp;
extern volatile float br_rotation_kd;
extern volatile float br_root_rs01_kp;
extern volatile float br_root_rs01_kd;
extern volatile float br_root_m2006_position_kp;
extern volatile float br_root_m2006_position_ki;
extern volatile float br_root_m2006_position_kd;
extern volatile float br_root_m2006_speed_kp;
extern volatile float br_root_m2006_speed_ki;
extern volatile float br_root_m2006_speed_kd;
#define BR_LEFT_ROOT_JOINT_PER_OUTPUT 1.0f

#define BR_LEFT_ROOT_START_RAD 0.0f

#define BR_LEFT_ROOT_NM_PER_A 0.0f

extern rs00_t rs00_larm[2], rs00_rarm[2];
extern rs05_t rs05_larm, rs05_rarm;
extern j4310_t j4310_larm, j4310_rarm;
extern rs01_t rs01_rarm;

static inline void configure_motor_gains(void)
{
    rs00_larm[0].mit_kp = br_shoulder_kp;
    rs00_larm[0].mit_kd = br_shoulder_kd;
    rs00_rarm[0].mit_kp = br_shoulder_kp;
    rs00_rarm[0].mit_kd = br_shoulder_kd;
    rs00_larm[1].mit_kp = br_elbow_kp;
    rs00_larm[1].mit_kd = br_elbow_kd;
    rs00_rarm[1].mit_kp = br_elbow_kp;
    rs00_rarm[1].mit_kd = br_elbow_kd;
    j4310_larm.mit_kp = br_wrist_kp;
    j4310_larm.mit_kd = br_wrist_kd;
    j4310_rarm.mit_kp = br_wrist_kp;
    j4310_rarm.mit_kd = br_wrist_kd;
    rs05_larm.mit_kp = br_rotation_kp;
    rs05_larm.mit_kd = br_rotation_kd;
    rs05_rarm.mit_kp = br_rotation_kp;
    rs05_rarm.mit_kd = br_rotation_kd;
    rs01_rarm.mit_kp = br_root_rs01_kp;
    rs01_rarm.mit_kd = br_root_rs01_kd;

}

#endif
