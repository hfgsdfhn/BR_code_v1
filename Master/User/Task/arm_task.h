
#ifndef ARM_TASK_H
#define ARM_TASK_H
#include "../Mechanism/Upper/upper.h"
#include "../Peripheral/CAN/bsp_can.h"

#include <stdbool.h>
#include <stdint.h>

/* 鍏宠妭/鍚哥洏鍒颁綅鍒ゅ畾瀹瑰樊锛堝害锛夛細|鍙嶉瑙?- 鐩爣瑙抾 <= ARM_REACH_TOLERANCE_DEG 瑙嗕负鍒颁綅 */
#define ARM_REACH_TOLERANCE_DEG 1.0f

/* USART10 閳?娑撳﹣缍呴張?娴滃矁绻橀崚璺烘姎閸欏倹鏆熼敍鍫濇姎閺嶇厧绱＄憴?arm_task.c閿?*/
#define ARM_LINK_MASK        0x03u
#define ARM_LINK_PERIOD_MS   5u
#define ARM_LINK_PAYLOAD_LEN (1u + 2u * ARM_JOINT_COUNT * 2u)
#define ARM_LINK_FRAME_MAX   32u

/* USART10 閳?閺冪姷鍤?DAPLink 閳?娑撳﹣缍呴張鐚寸窗閹跺﹣琚遍懛鍌氬彠閼哄倽顫楅幍鎾冲瘶閹存劒绨╂潻娑樺煑鐢冨絺閸?*/
void Arm_LinkTxService(uint32_t now_ms);
extern volatile uint8_t gpio_pb6;
extern volatile uint8_t gpio_pb7;
extern volatile uint8_t gpio_pd7;
extern volatile uint8_t gpio_pd1;
extern volatile uint8_t gpio_pd3;
extern volatile uint8_t gpio_pd4;
extern volatile uint8_t gpio_pd5;
extern volatile uint8_t arm_low_low_mode_enable;
/* 0: powered and damping, 1: powered and control mode. */
extern volatile uint8_t arm_enable;
extern volatile uint8_t arm_debug_ik_success[2];
extern volatile uint8_t arm_debug_target_source[2];
extern volatile uint8_t arm_debug_online[2];
extern volatile uint8_t arm_debug_ik_target_valid[2];
/* PA6 妤?+ PA5 娴?濡€崇础娑撳娈戦崗澶屾暩濡偓濞村绮ㄩ弸婊愮礄1=濡偓濞村鍩岀憴锕€褰傞敍灞藉涧濡偓濞村绗夐崝銊ょ稊閿涘鈧?*/
extern volatile uint8_t arm_photo_triggered;
extern volatile uint32_t arm_photo_edge_count;

extern volatile float arm_pose_pd11[2][ARM_JOINT_COUNT];
extern volatile float arm_pose_pd13[2][ARM_JOINT_COUNT];
extern volatile float arm_pose_pd13_1[2][ARM_JOINT_COUNT];
extern volatile float arm_pose_pd13_2[2][ARM_JOINT_COUNT];
extern volatile float arm_pose_pd14[2][ARM_JOINT_COUNT];
extern volatile float arm_pose_pd15[2][ARM_JOINT_COUNT];
extern volatile float arm_pose_pd15_1[2][ARM_JOINT_COUNT];
extern volatile float xarm_pose_pd13[2][ARM_JOINT_COUNT];
extern volatile float xarm_pose_pd13_1[2][ARM_JOINT_COUNT];
extern volatile float xarm_pose_pd13_2[2][ARM_JOINT_COUNT];

extern volatile float xarm_pose_pd13_3[2][ARM_JOINT_COUNT];
extern volatile float xarm_pose_pd13_4[2][ARM_JOINT_COUNT];
extern volatile float xarm_pose_pd15[2][ARM_JOINT_COUNT];
extern volatile float xarm_pose_pd15_1[2][ARM_JOINT_COUNT];


extern volatile uint8_t arm_joint_zero_calibration[2][5];

void Arm_ApplyDualPose(const volatile float left_pose[ARM_JOINT_COUNT], const volatile float right_pose[ARM_JOINT_COUNT]);
void Arm_StartXarmPd13Transition(void);
void Arm_StartXarmPd13FinalPose(void);
void Arm_StartXarmPd13Pose4Only(void);
uint8_t Arm_IsXarmPd13TransitionActive(void);
void Arm_ApplyDualElbowPose(const volatile float left_pose[ARM_JOINT_COUNT], const volatile float right_pose[ARM_JOINT_COUNT]);
void Arm_ApplySinglePose(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT]);
void Arm_ApplySinglePosePreserveRotation(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT]);
void Arm_ApplyDualPosePreserveRotation(const volatile float left_pose[ARM_JOINT_COUNT], const volatile float right_pose[ARM_JOINT_COUNT]);
void Arm_ApplyDualPoseRotation(float left_rotation, float right_rotation);
/* 閸欘亣顔曠純顔煎礋娑擃亜鍙ч懞鍌滄畱閻╊喗鐖ｇ憴鎺炵礉娣囨繃瀵旂拠銉ュ彠閼哄倻骞囬張澶嬪付閸掕埖膩瀵?*/
bool Arm_ApplyJointTargetDegrees(uint8_t arm, arm_joint_t joint, float degrees);
/* 閼奉亜濮╁Ο鈥崇础閿涙矮浜掕ぐ鎾冲閺堫偆顏崸鎰垼娑撻缚鎹ｉ悙纭呯箻閸?闁偓閸?IK閿涘潊4 閸ㄥ倻娲挎禍搴℃勾闂堫澁绱氶敍灞间簰閸欏﹥婀粩顖滃仯閸?*/
void Arm_AutoEnterIK(uint8_t arm);
void Arm_AutoExitIK(uint8_t arm);
void Arm_AutoSetIKJog(uint8_t arm, uint8_t positive_axes, uint8_t negative_axes);
void Arm_AutoSetIKVertical(uint8_t arm, bool enable);

void Arm_TaskInit(void);
void Arm_TaskStop(void);
void Arm_Task(void *argument);
void Arm_OnFrame(const can_frame_t *frame);
bool Arm_TxQueueInit(void);

#define ARM_PAIR_PULSE_MS 100U

#define ARM_STAGED_SHOULDER_LEAD_MS 200U
#define ARM_PD13_SHOULDER_LEAD_MS 500U
#define ARM_POSE_REACH_TIMEOUT_MS 1500U

#endif
