
#ifndef BR_CUP_CONFIG_H
#define BR_CUP_CONFIG_H

#define BR_M2006_UPPER_CUP_ID2_MAX_DEG 335.0f 
#define BR_M2006_LOWER_CUP_ID2_MAX_DEG 850.0f

#define BR_M2006_UPPER_CUP_STP23L_MAX_DEG 0.0f
#define BR_M2006_LOWER_CUP_STP23L_MAX_DEG 0.0f
#define BR_M2006_CUP_ID3_MAX_DEG 190.0f

#define BR_M2006_CUP0_TRAJECTORY_TIME_S 0.0f
#define BR_M2006_CUP0_USE_QUINTIC 0U
#define BR_M2006_CUP1_TRAJECTORY_TIME_S 0.5f
#define BR_M2006_CUP1_ROTATION_TRAJECTORY_TIME_S 1.0f
#define BR_M2006_CUP1_USE_QUINTIC 1U
#define BR_EL05_UCUP_TRAJECTORY_TIME_S 0.5f
#define BR_EL05_UCUP_ROTATION_TRAJECTORY_TIME_S 1.0f
#define BR_EL05_UCUP_USE_QUINTIC 1U
#define BR_EL05_UCUP_TRAJECTORY_MAX_ACCEL_RAD_S2 45.0f
#define BR_J4310_UCUP_TRAJECTORY_TIME_S 0.5f
#define BR_AUX_M3508_TRAJECTORY_TIME_S 0.5f

#define BR_M2006_SPEED_RAMP_ACCEL_RAD_S2 20.0f
#define BR_M2006_CUP0_TRAJECTORY_MAX_SPEED_RAD_S 20.35987756f
#define BR_M2006_CUP0_TRAJECTORY_MAX_ACCEL_RAD_S2 20.0f
#define BR_M2006_CUP1_TRAJECTORY_MAX_SPEED_RAD_S 52.35987756f
#define BR_M2006_CUP1_TRAJECTORY_MAX_ACCEL_RAD_S2 50.0f

#define BR_M2006_CUP0_POSITION_KP 70.247779608f
#define BR_M2006_CUP0_POSITION_KI 100.359877560f
#define BR_M2006_CUP0_POSITION_KD 0.0f
#define BR_M2006_CUP0_SPEED_KP 2.0f
#define BR_M2006_CUP0_SPEED_KI 10.0f
#define BR_M2006_CUP0_SPEED_KD 0.0f

#define BR_M2006_CUP1_POSITION_KP 70.247779608f
#define BR_M2006_CUP1_POSITION_KI 100.359877560f
#define BR_M2006_CUP1_POSITION_KD 0.0f
#define BR_M2006_CUP1_SPEED_KP 2.0f
#define BR_M2006_CUP1_SPEED_KI 10.0f
#define BR_M2006_CUP1_SPEED_KD 0.0f

#define BR_J4310_UCUP_MIT_KP 200.0f
#define BR_J4310_UCUP_MIT_KD 1.5f
#define BR_EL05_UCUP_MIT_KP 200.0f
#define BR_EL05_UCUP_MIT_KD 1.5f

typedef enum
{
    CUP_PREPARE = 0U,
    CUP_LFIRST_CATCH,
    CUP_LFIRST_PLACE,
    CUP_LSECOND_CATCH,
    CUP_LSECOND_PLACE,
    CUP_LTHIRD_CATCH,
    CUP_LTHIRD_PLACE,
    CUP_RFIRST_CATCH,
    CUP_RFIRST_PLACE,
    CUP_RSECOND_CATCH,
    CUP_RSECOND_PLACE,
    CUP_RTHIRD_CATCH,
    CUP_RTHIRD_PLACE,
    CUP_END
} cup_act_t;


extern volatile float br_el05_ucup_mit_kp;
extern volatile float br_el05_ucup_mit_kd;

extern volatile float br_j4310_ucup_mit_kp;
extern volatile float br_j4310_ucup_mit_kd;
extern volatile float br_j4310_ucup_trajectory_time_s;

extern volatile float br_m2006_cup0_position_kp;
extern volatile float br_m2006_cup0_position_ki;
extern volatile float br_m2006_cup0_position_kd;
extern volatile float br_m2006_cup0_speed_kp;
extern volatile float br_m2006_cup0_speed_ki;
extern volatile float br_m2006_cup0_speed_kd;

extern volatile float br_m2006_cup1_position_kp;
extern volatile float br_m2006_cup1_position_ki;
extern volatile float br_m2006_cup1_position_kd;
extern volatile float br_m2006_cup1_speed_kp;
extern volatile float br_m2006_cup1_speed_ki;
extern volatile float br_m2006_cup1_speed_kd;

#endif
