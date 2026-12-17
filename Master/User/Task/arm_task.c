#include "arm_task.h"
#include "../Communication/guangdian.h"
#include "../Peripheral/CAN/bsp_can.h"
#include "cmsis_os2.h"
#include "cup_task.h"
#include "my_main.h"
#include "status_task.h"
#include "upper.h"
#include "usart.h"
#include <math.h>
#include <string.h>

#define ARM_PAIR_PULSE_MS 100U

#define ARM_STAGED_SHOULDER_LEAD_MS 200U
#define ARM_PD13_SHOULDER_LEAD_MS 500U
#define ARM_POSE_REACH_TIMEOUT_MS 1500U

osMutexId_t br_mutex;
volatile float arm_target[2][ARM_JOINT_COUNT];
volatile float br_mit_tau[2][ARM_JOINT_COUNT];
volatile arm_mode_t arm_mode[2][ARM_JOINT_COUNT];
volatile uint8_t arm_remote_select;
volatile uint8_t arm_low_low_mode_enable;
volatile uint8_t arm_enable = 0U;
volatile uint8_t arm_debug_ik_success[2];
volatile uint8_t arm_debug_target_source[2];
volatile uint8_t arm_debug_online[2];
volatile uint8_t arm_debug_ik_target_valid[2];
volatile bool startup_hold_latched[2][ARM_JOINT_COUNT];
static int8_t arm_ik_target_direction[2][3] = {{-1, -1, -1}, {-1, -1, -1}};
static uint8_t dual_pose_sequence;
static uint8_t dual_pose_sequence_stage;
static bool xarm_pd13_elbow_pending;
static uint32_t xarm_pd13_elbow_deadline;
static bool xarm_pd13_4_shoulder_pending;
static uint32_t xarm_pd13_4_shoulder_deadline;
static bool xarm_pd13_hold_before_final;

volatile uint8_t arm_photo_triggered;
volatile uint32_t arm_photo_edge_count;

static uint32_t pa8_pulse_deadline;
static uint8_t pa8_pulse_active;
static uint32_t pa12_pulse_deadline;
static uint8_t pa12_pulse_active;

static void Arm_ServiceOutputPairs(void)
{
    if (pa8_pulse_active != 0U && (int32_t)(HAL_GetTick() - pa8_pulse_deadline) >= 0)
    {
        gpio_pd0 = 0U;
        gpio_pd11 = 0U;
        pa8_pulse_active = 0U;
    }
    if (pa12_pulse_active != 0U && (int32_t)(HAL_GetTick() - pa12_pulse_deadline) >= 0)
    {
        gpio_pc11 = 0U;
        gpio_pc10 = 0U;
        pa12_pulse_active = 0U;
    }
}

static void Arm_ResetSoftwareZeros(void);
static void Arm_StartPowerOnZeroing(void);
static void Arm_RequestAllJointMechanicalZeros(void);
void Arm_ApplyDualPosePreserveRotation(const volatile float left_pose[ARM_JOINT_COUNT],
                                               const volatile float right_pose[ARM_JOINT_COUNT]);

void Arm_ApplyDualElbowPose(const volatile float left_pose[ARM_JOINT_COUNT],
                                    const volatile float right_pose[ARM_JOINT_COUNT])
{
    if (left_pose == NULL || right_pose == NULL || br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    arm_target[ARM_LARM_INDEX][ARM_JOINT_ELBOW] = left_pose[ARM_JOINT_ELBOW];
    arm_target[ARM_RARM_INDEX][ARM_JOINT_ELBOW] = right_pose[ARM_JOINT_ELBOW];
    osMutexRelease(br_mutex);
}

static void Arm_ApplyDualShoulderPose(const volatile float left_pose[ARM_JOINT_COUNT],
                                      const volatile float right_pose[ARM_JOINT_COUNT])
{
    if (left_pose == NULL || right_pose == NULL || br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    arm_target[ARM_LARM_INDEX][ARM_JOINT_SHOULDER] = left_pose[ARM_JOINT_SHOULDER];
    arm_target[ARM_RARM_INDEX][ARM_JOINT_SHOULDER] = right_pose[ARM_JOINT_SHOULDER];
    osMutexRelease(br_mutex);
}

static uint8_t Arm_SelectedRemoteArm(void)
{
    return arm_remote_select != 0U ? ARM_RARM_INDEX : ARM_LARM_INDEX;
}

static void Arm_SeedIKTargetFromFeedback(uint8_t arm)
{
    if (arm >= 2U)
        return;
    Upper_SetArmIKTarget(arm, arm_end_position_world[arm][0],
                         arm_end_position_world[arm][1], arm_end_position_world[arm][2]);
}

static float Arm_RotationCommand(uint8_t arm, float base_degrees)
{
    if (arm < 2U && arm_ik_vertical_enabled[arm] != 0U)
        return base_degrees - arm_feedback_angle[arm][ARM_JOINT_ROOT];
    return base_degrees;
}

volatile float arm_pose_pd11[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 5.0f, 0.0f},
                                                    {0.0f, 0.0f, 0.0f, 5.0f, 0.0f}};
volatile float arm_pose_pd13[2][ARM_JOINT_COUNT] = {{0.0f, 140.0f, 104.0f, -25.0f, 0.0f},
                                                    {0.0f, 140.0f, 104.0f, -25.0f, 0.0f}};
volatile float arm_pose_pd13_1[2][ARM_JOINT_COUNT] = {{0.0f, 144.0f, 104.0f, -23.0f, 0.0f},
                                                      {0.0f, 144.0f, 104.0f, -23.0f, 0.0f}};
volatile float arm_pose_pd13_2[2][ARM_JOINT_COUNT] = {{0.0f, 10.0f, 35.0f, 15.0f, 0.0f},
                                                    {0.0f, 10.0f, 35.0f, 15.0f, 0.0f}};
volatile float arm_pose_pd14[2][ARM_JOINT_COUNT] = {{0.0f, 10.0f, 35.0f, 15.0f, 0.0f},
                                                    {0.0f, 10.0f, 35.0f, 15.0f, 0.0f}};
volatile float arm_pose_pd15[2][ARM_JOINT_COUNT] = {{0.0f, 70.0f, 68.0f, 43.0f, 0.0f},
                                                    {0.0f, 70.0f, 68.0f, 43.0f, 0.0f}};
volatile float arm_pose_pd15_1[2][ARM_JOINT_COUNT] = {{0.0f, 63.4f, 83.6f, 9.56f, 0.0f},
                                                    {0.0f, 63.4f, 83.6f, 9.56f, 0.0f}};
volatile float xarm_pose_pd13[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {0.0f, 0.0f, 38.87f, -41.10f, 0.0f}};
volatile float xarm_pose_pd13_1[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {-90.0f, 58.42f, 38.87f, -41.10f, 0.0f}};
volatile float xarm_pose_pd13_2[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {-90.0f, 55.07f, 55.37f, -60.86f, 0.0f}};
volatile float xarm_pose_pd13_3[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {0.0f, 0.0f, 32.73f, 5.17f, 0.0f}};
volatile float xarm_pose_pd13_4[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {0.0f, 65.00f, 83.00f, 18.00f, 0.0f}};
volatile float xarm_pose_pd15[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
volatile float xarm_pose_pd15_1[2][ARM_JOINT_COUNT] = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                                                    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}};
float br_joint_velocity[2][ARM_JOINT_COUNT];
bool br_grip[2];
volatile uint8_t arm_joint_zero_calibration[2][ARM_JOINT_COUNT];
volatile bool arm_zero_calibration_started[2];

void Arm_OnFrame(const can_frame_t *frame)
{
    Upper_OnFrame(&upper_state, frame);
    SuctionCup_OnFrame(frame);
    SCB_CleanDCache_by_Addr(arm_feedback_angle, sizeof(arm_feedback_angle));
    SCB_CleanDCache_by_Addr(suction_feedback_angle, sizeof(suction_feedback_angle));
}
void Arm_TaskInit(void)
{
    memset(&upper_state, 0, sizeof(upper_state));
    memset((void *)arm_target, 0, sizeof(arm_target));
    memset((void *)br_mit_tau, 0, sizeof(br_mit_tau));
    memset(br_joint_velocity, 0, sizeof(br_joint_velocity));
    memset(br_grip, 0, sizeof(br_grip));
    arm_remote_select = 0U;
    arm_low_low_mode_enable = 0U;
    memset((void *)arm_joint_zero_calibration, 0, sizeof(arm_joint_zero_calibration));
    memset((void *)arm_zero_calibration_started, 0, sizeof(arm_zero_calibration_started));
    memset((void *)startup_hold_latched, 0, sizeof(startup_hold_latched));
    memset((void *)arm_end_target_world, 0, sizeof(arm_end_target_world));
    memset((void *)arm_ik_enable, 0, sizeof(arm_ik_enable));
    memset((void *)arm_ik_vertical_enabled, 0, sizeof(arm_ik_vertical_enabled));
    memset((void *)arm_ik_second_rs00_prefer_small, 0, sizeof(arm_ik_second_rs00_prefer_small));
    for (unsigned arm = 0U; arm < 2U; ++arm)
        for (unsigned axis = 0U; axis < 3U; ++axis)
            arm_ik_target_direction[arm][axis] = -1;
    memset(&Arm_larm, 0, sizeof(Arm_larm));
    memset(&Arm_rarm, 0, sizeof(Arm_rarm));
    for (unsigned arm = 0; arm < 2U; arm++)
        for (unsigned joint = 0; joint < ARM_JOINT_COUNT; joint++)
            arm_mode[arm][joint] =
                (arm == ARM_LARM_INDEX && joint == ARM_JOINT_ROOT) ? ARM_MODE_POSITION : ARM_MODE_MIT;

    Arm_ResetSoftwareZeros();
}

void Arm_TaskStop(void)
{
    arm_enable = 0U;
}

bool Arm_TxQueueInit(void)
{
    if (br_mutex == NULL)
        br_mutex = osMutexNew(NULL);
    return br_mutex != NULL;
}

static bool arm_set_command(uint8_t arm, arm_joint_t joint, arm_mode_t mode, float target, float tau)
{
    if (arm >= 2U || joint >= ARM_JOINT_COUNT || !isfinite(target) || !isfinite(tau) || br_mutex == NULL)
        return false;
    osMutexAcquire(br_mutex, osWaitForever);
    arm_mode[arm][joint] = mode;
    arm_target[arm][joint] = Upper_ClampJointTarget(arm, joint, target);
    br_mit_tau[arm][joint] = tau;
    osMutexRelease(br_mutex);
    return true;
}

bool Upper_SetJointMIT(uint8_t arm, arm_joint_t joint, float tau_nm, float output_degrees)
{
    return arm_set_command(arm, joint, ARM_MODE_MIT, output_degrees, tau_nm);
}

bool Upper_SetJointModeTarget(uint8_t arm, arm_joint_t joint, arm_mode_t mode, float target_degrees)
{
    return arm_set_command(arm, joint, mode, target_degrees, 0.0f);
}

bool Upper_SetJointDegrees(uint8_t arm, arm_joint_t joint, float degrees)
{
    return arm_set_command(arm, joint, ARM_MODE_POSITION, degrees, 0.0f);
}

/* 闂傚倸鍊风粈渚€骞夐敓鐘冲仭妞ゆ牗绋撻々鍙夌節闂堟侗鍎忛柡瀣╃閳规垿宕掑搴ｅ姼闂佽棄鍟伴崰鏍蓟閻斿吋鐒介柨鏃囨硶閺佹牕顪冮妶鍛鐎规洦鍓熼崺銉﹀緞閹邦剛顔撻梺鍛婂壃閸涱垱鏅ㄩ梻鍌欑閹诧繝顢旈幖浣哥倞闁靛鍎查悿鍛存⒒娴ｄ警鐒鹃柡鍫墰閸掓帒顓兼径瀣患闂備緡鍓欑粔鐢告偂閻斿吋鐓冮柛婵嗗瀹搞儵鏌＄€ｎ剙鏋涢柡宀嬬秮瀵粙鎮介崹顐还闂備胶鎳撳鍫曞箰閹剁晫宓侀柟鐑橆殕閸婄兘鏌ｉ姀鈽嗗晱婵℃彃鍢查埞鎴︽倻閸モ晛鍩屽┑鐐额嚋婵″洭骞戦姀銈呯妞ゅ繋绀佹禍楣冩煕椤垵浜濋柍閿嬪浮閺岀喐顦版惔鈾€鏋呮繝纰夌磿閸忔ɑ淇婇悜钘壩ㄩ柕澹應妲堥梻鍌氬€烽懗鍫曞储瑜旈獮鏍敃閿曗偓绾惧綊鏌涘┑鍕姢缂佲偓婵犲洦鍊甸柨婵嗛閺嬫稓绱掗埀顒勫醇閳垛晛浜炬鐐茬仢閸旀碍绻涚拠褏鐣甸柟顕€绠栭弻鍡楊吋閸℃瑥骞嶉梺鑽ゅО閸斿矂藝椤栫偛鐤い鎰堕檮閸嬪倿鏌熺€电浠掔紒璇叉閵囧嫰寮介妸锝勭捕闂佺顑嗛幐鎼佹偩閻戣棄鐐婇柍鍝勶攻閺併倝姊? * 闂傚倸鍊风粈渚€骞夐敓鐘冲仭闁靛鏅滈崑顏堟煕閵夘喖澧梻鍌ゅ灦閺屻劑寮撮悙娴嬪亾閹间礁绀冮柍褜鍓熼幃宄邦煥閸涱収鏆柣銏╁灡鐢€崇暦濠靛唯闁靛鍠楅崑銉モ攽閻愭潙鐏﹂柣鐕佸灦閹偤鎮欓鍙ョ盎闂佺懓澧介幊鎾诲触瑜版帗鐓?MIT闂傚倸鍊烽悞锔锯偓绗涘懐鐭欓柟杈鹃檮閸嬪鏌涢埄鍐姇闁稿鍔嶉妵鍕箛閸洘顎嶉梺缁樻尭閸婂鍩€椤掆偓缁犲秹宕曢柆宥呯疇閹兼惌鐓夌紞鏍煛閸愩劎澧涢柣鎾存礋閺岀喖骞嗚閿涘秹寮崼婵愭富闁靛牆鍊瑰▍鎾绘煕濞嗗繐鏆ｇ€殿噮鍋勯濂稿幢濡ゅ啰鐛繝鐢靛仦閸ㄨ泛顫濋妸鈹у洭顢氶埀顒勫蓟閳╁啫绶為柛鈩兩戦悵鏇㈡⒑閼姐倕鏆遍柡鍛Т閻ｇ兘骞庨懞銉у弳闁诲函缍嗛崗姗€寮搁弽顓熷€垫鐐茬仢閸旀岸鏌ｅΔ鈧Λ婵嗙暦閵忋倕绠绘い鏃傛櫕閸?Upper_SetJointDegrees 闂傚倸鍊搁崐椋庢閿熺姴鐭楅煫鍥ㄦ礀缁躲倕螖閿濆懎鏆為柛瀣儔濮婃椽顢楅埀顒傜矓鐎靛摜鐭嗛柛鈩冪⊕閻撴洟鏌曟径娑氬埌濠碘€炽偢閺?POSITION闂?*/
bool Arm_ApplyJointTargetDegrees(uint8_t arm, arm_joint_t joint, float degrees)
{
    if (arm >= 2U || joint >= ARM_JOINT_COUNT || !isfinite(degrees) || br_mutex == NULL)
        return false;
    osMutexAcquire(br_mutex, osWaitForever);
    arm_target[arm][joint] = Upper_ClampJointTarget(arm, joint, degrees);
    osMutexRelease(br_mutex);
    return true;
}

/* 闂傚倸鍊烽懗鍫曞储瑜旈妴鍐╂償閵忋埄娲稿┑鐘诧工鐎氼參宕ｈ箛娑欑厓閺夌偞澹嗙€靛ジ鏌ｉ弮鍌氬付闁诲繐纾埀顒冾潐濞叉牕煤閵娾斂鈧線宕ㄧ€涙鍘告繝銏ｆ硾濡瑥鈻嶉崱娆戠＜閻庯綆鍋勯悘瀵糕偓?IK闂傚倸鍊烽悞锔锯偓绗涘懐鐭欓柟鐑橆殕閸庢銇勯弮鍌涙珪妞も晜鐓￠弻鐔兼倻濡崵锛樻繛瀛樼矊缂嶅﹪寮婚悢鐓庣畾鐟滃秹寮虫潏銊ｄ簻闁靛牆鎳忛崵鍥煛瀹€瀣瘈鐎规洖銈搁、鏇綖椤撶姵鏅煎┑锛勫亼閸婃洖霉濮樿泛绀堥柣鏃堫棑閺嗭箓鏌熼梻瀵割槮缂佺姵绋掗妵鍕箻鐠虹洅銏ゆ煟韫囨岸鍝虹紒缁樼⊕濞煎繘宕滆钃辩紓鍌欑贰閸犳牠鎮ц箛娑樼鐟滅増甯楅崑鍕煕韫囨洖甯堕柛鎿冨枛椤啴濡堕崱妯锋嫽闂佸搫鎷嬮崑濠傜暦鐟欏嫮闄勯柛娑橈功閸欏棗鈹戦悙鏉戠仸妞ゎ厼鐗忛埀顒佺婢瑰棛妲愰幒鎾寸秶闁靛鍎虫导宀勬倵鐟欏嫭纾搁柛搴ｆ暬閵嗕礁鈽夐姀鈥斥偓鐑芥煃鏉炵増顦峰瑙勬礋濮婅櫣鍖栭弴鐐测拤濡炪倖娲橀幐鎶界嵁閹烘嚦鏃堝礃閵娧佸亰闂傚倷绀侀幖顐︽偋閹炬剚鐒界憸鏃堝春閵忥絿鐤€婵炴垶鐟ч崢?a4 闂傚倸鍊烽悞锕傚箖閸洖绀夌€光偓閸曨偆锛欓柣鐘叉穿椤ュ棗煤椤忓嫮顔囬柟鑹版彧缂嶅棗煤閹间焦鐓欓柤娴嬫櫈钘熼梺鍛婃尰缁诲牆鐣烽悢鎼炲亝闁告劏鏂侀幏濠氭⒑閸撴彃浜濈紒瀣灴閹﹢顢旈崼鐔锋畽闂佸啿鎼崯鐘诲磻?*/
void Arm_AutoEnterIK(uint8_t arm)
{
    if (arm >= 2U)
        return;
    Arm_SeedIKTargetFromFeedback(arm);
    Upper_SetArmIKEnabled(arm, true);
    arm_ik_vertical_enabled[arm] = 1U;
    for (uint8_t axis = 0U; axis < 3U; ++axis)
        arm_ik_target_direction[arm][axis] = 1;
}

/* 闂傚倸鍊烽懗鍫曞储瑜旈妴鍐╂償閵忋埄娲稿┑鐘诧工鐎氼參宕ｈ箛娑欑厓閺夌偞澹嗙€靛ジ鏌ｉ弮鍌氬付闁诲繐纾埀顒冾潐濞叉牕煤閵娾斂鈧線宕ㄧ€涙ǚ鎷绘繛鎾磋壘濞层倖绂嶉幇鐗堢厱閻庯綆鍋呭畷宀勬煛?IK闂傚倸鍊烽悞锔锯偓绗涘懐鐭欓柟鐑橆殕閸ゅ苯螖閿濆懎鏆欓柣顓燁殘閹叉悂寮崼婵婃憰闂佸憡绋掑娆撶嵁閵忊剝鍙忛柨婵嗘椤曟粓鎮介銈囩瘈闁诡喕鍗抽、姘跺焵椤掑嫬绠犳繝濠傜墛閸嬨劍绻涢崼婵勪粧缂佹墎鏅犲缁樻媴閻戞ê娈岄梺鍦拡閸嬪﹨妫熼梻渚囧墮缁夊澹曟繝姘叆婵犻潧妫Σ鍝ョ磼閳ь剚寰勭€ｃ劋绨诲銈嗘尵閸犲海绮缁辨帡鍩€椤掍礁绶為柟閭﹀幐閹峰搫顪冮妶鍡楀潑闁稿鎹囬弻锝堢疀閺冨倻鐤勯悗瑙勬磸閸ㄨ姤淇婇崼鏇炲窛妞ゅ繐鎳愭禍鏍⒑鐠囨彃鍤辩紓宥呮瀹曟粌顫濋鑺ョ亖閻庡厜鍋撻柛鏇ㄥ墰閸樼數绱撴担鍓插剱閻庣瑳鍥ㄥ剹婵°倕鎳忛悡?*/
void Arm_AutoExitIK(uint8_t arm)
{
    if (arm >= 2U)
        return;
    Upper_SetArmIKEnabled(arm, false);
    Upper_SetArmIKJog(arm, 0U, 0U);
    arm_ik_vertical_enabled[arm] = 0U;
}

/* 闂傚倸鍊烽懗鍫曞储瑜旈妴鍐╂償閵忋埄娲稿┑鐘诧工鐎氼參宕ｈ箛娑欑厓閺夌偞澹嗙€靛ジ鏌ｉ弮鍌氬付闁诲繐纾埀顒冾潐濞叉牕煤閵娾斂鈧線宕ㄧ€涙ǚ鎷洪梺鍛婄箓鐎氼喗鏅堕柆宥嗙厱閻庯綆浜濋ˉ銏°亜閵忊剝顥堟い銏☆殜瀹曠喖顢楅埀顒勫焵椤掑倸鍘撮柡宀嬬秮閹垽宕ㄦ繝鍕殥闁荤偞姘ㄩ崰鏍ь潖濞差亜绠伴幖杈剧岛婵洤顪冮妶鍡楃閻忓浚娲恑tive_axes/negative_axes 濠?0/1/2 = X/Y/Z */
void Arm_AutoSetIKJog(uint8_t arm, uint8_t positive_axes, uint8_t negative_axes)
{
    if (arm >= 2U)
        return;
    Upper_SetArmIKJog(arm, positive_axes, negative_axes);
}

/* 闂傚倸鍊烽懗鍫曞储瑜旈妴鍐╂償閵忋埄娲稿┑鐘诧工鐎氼參宕ｈ箛娑欑厓閺夌偞澹嗙€靛ジ鏌ｉ弮鍌氬付闁诲繐纾埀顒冾潐濞叉牕煤閵娾斂鈧線宕ㄧ€涙ê鈧灚绻涢崼婵堜虎闁哄鐩弻鐔哄枈閸楃偘鍠婇悗?a4 闂傚倸鍊烽悞锕傚箖閸洖绀夌€光偓閸曨偆锛欓柣鐘叉穿椤ュ棗煤椤忓嫮顔囬柟鑹版彧缂嶅棗煤閹间焦鐓欓柤娴嬫櫈钘熼梺鍛婃尰缁诲牆鐣烽悢鎼炲亝闁告劏鏂侀幏濠氭⒑閸撴彃浜介柛瀣噽濞嗐垹鈽夊杈╋紲闁哄鐗勯崝搴ㄥ箠閸愨斂浜滈柡鍌濇硶缁犺鈹戦敍鍕幋濠碉紕鍏樻俊鐑藉Ψ瑜庨埢鏇㈡⒒?pitch 闂?-90闂傚倷绀佸﹢閬嶅磿閵堝棛绠惧┑鐘叉搐閺嬩胶鈧箍鍎卞Λ妤冩閻愬绠鹃柟瀵稿仦閻ㄦ垶銇勯敂璇叉灈闁宠鍨块、姘跺幢濞嗗繐鐓傜紓鍌欒兌缁垶宕濆▎鎾跺祦濠电姴娲ら獮銏＄箾閹寸伝顏堟偟濮椻偓濮婅櫣绱掑Ο娲绘⒖閻庤娲熷褔鍩㈤幘璇查唶闁哄洨鍠撻崢钘夘渻閵堝骸浜介柛鎾寸懄娣囧﹪鎳栭埡鍌氭瀾闂佺粯顨呴悧蹇涘矗閳ь剙鈹戦纭峰伐闁靛牏顭堥悾鐑芥晲閸℃绐炲┑鈽嗗灠閹碱偊藟濠靛鈷戦柤濮愬€曟禒锕傛煕閹存繄绉虹€规洘鍨垮畷鐔碱敍濮橆厽袣闂備胶纭堕崜婵堢矙閹烘纾跨€广儱顦伴悡鏇㈡煛閸ャ儱濡煎褌鍗抽弻鏇㈠醇椤掆偓椤╊剛绱掓潏銊ョ闁逞屽墾缂嶅棙绂嶉崼鏇炵？闁归偊鍠氱壕濂告煛閸屾侗鍎ラ柣鎾冲悑椤?*/
void Arm_AutoSetIKVertical(uint8_t arm, bool enable)
{
    if (arm >= 2U)
        return;
    arm_ik_vertical_enabled[arm] = enable ? 1U : 0U;
}

void Upper_QueueArmPositions(bool enable)
{
    arm_enable = enable ? 1U : 0U;
    suction_enable = enable ? 1U : 0U;
    if (!enable)
        Arm_TaskStop();
}

static void Arm_ApplyRemotePose(const volatile float pose[2][ARM_JOINT_COUNT], bool preserve_rotation)
{
    uint8_t arm = arm_remote_select != 0U ? ARM_RARM_INDEX : ARM_LARM_INDEX;
    if (pose == NULL || br_mutex == NULL)
        return;
    arm_debug_target_source[arm] = 1U;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; joint++)
    {
        if (preserve_rotation && joint == ARM_JOINT_ROTATION)
            continue;
        arm_target[arm][joint] = pose[arm][joint];
    }
    osMutexRelease(br_mutex);
}

void Arm_ApplySinglePose(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT])
{
    if (arm >= 2U || pose == NULL || br_mutex == NULL)
        return;
    arm_debug_target_source[arm] = 1U;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
        arm_target[arm][joint] = pose[joint];
    osMutexRelease(br_mutex);
}

void Arm_ApplySinglePosePreserveRotation(uint8_t arm, const volatile float pose[ARM_JOINT_COUNT])
{
    if (arm >= 2U || pose == NULL || br_mutex == NULL)
        return;
    arm_debug_target_source[arm] = 1U;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        if (joint == ARM_JOINT_ROTATION)
            continue;
        arm_target[arm][joint] = pose[joint];
    }
    osMutexRelease(br_mutex);
}

void Arm_ApplyDualPose(const volatile float left_pose[ARM_JOINT_COUNT],
                              const volatile float right_pose[ARM_JOINT_COUNT])
{
    if (left_pose == NULL || right_pose == NULL || br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        arm_target[ARM_LARM_INDEX][joint] = left_pose[joint];
        arm_target[ARM_RARM_INDEX][joint] = right_pose[joint];
    }
    osMutexRelease(br_mutex);
}

void Arm_ApplyDualPosePreserveRotation(const volatile float left_pose[ARM_JOINT_COUNT],
                                               const volatile float right_pose[ARM_JOINT_COUNT])
{
    if (left_pose == NULL || right_pose == NULL || br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        if (joint == ARM_JOINT_ROTATION)
            continue;
        arm_target[ARM_LARM_INDEX][joint] = left_pose[joint];
        arm_target[ARM_RARM_INDEX][joint] = right_pose[joint];
    }
    osMutexRelease(br_mutex);
}

void Arm_ApplyDualPoseRotation(float left_rotation, float right_rotation)
{
    if (br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    arm_target[ARM_LARM_INDEX][ARM_JOINT_ROTATION] = left_rotation;
    arm_target[ARM_RARM_INDEX][ARM_JOINT_ROTATION] = right_rotation;
    osMutexRelease(br_mutex);
}

static uint8_t staged_pose_mask;                 /* bit0=闂備浇顕ф鍝ョ礊婵犲偆鐒介柤濮愬€楁稉宥夋煙閻戞﹩娈旈梻?bit1=闂傚倸鍊风粈渚€骞夐敓鐘冲仭闁靛鏅滈崑顏堟煕閵夘喖澧梻鍌ゅ灦閺屻劑寮撮悙娴嬪亾瑜版帒鐤?=婵犵數濮烽弫鎼佸磻濞戞瑥绶為柛銉墮缁€鍫熺節闂堟稒锛旈柤鏉跨仢闇夐柨婵嗘噹椤ュ繘鏌涢妶鍡╂疁闁哄本绋戦埥澶愬础閻愬浜梻浣瑰▕閺€鍗炍涢崘顔肩畺閻犻缚銆€濡插牊淇婇婵嗕汗濞寸厧娲ら埞鎴︽倷閼碱剙顤€闂佹悶鍔岄悥濂哥嵁韫囨稑宸濇い鎾楀啯鍊梻?*/
static uint32_t staged_pose_deadline;
static const volatile float *staged_pose_row[2]; /* 婵犵數濮甸鏍闯椤栨粌绶ら柣锝呮湰瀹曞弶淇婇妶鍛櫣闂傚偆鍨堕弻銊╁棘閸喒鎸冪紓浣哄У濮婂綊濡甸崟顖氱闁挎繂妫涢妴濠囨⒑鐠嬪骸鍟﹢鎵磼缂佹娲寸€规洜鍘ч…銊╁川椤栨ê浠┑锛勫亼閸婃劙寮查鍫熲挃闁告洦鍘鹃惌娆忣熆鐠哄搫顦柛瀣崌閺佹劖鎯斿┑鍫㈡晨缂傚倷绀佸璺侯渻娴犲钃熼柨婵嗩槸鎯熼梺闈涱槶閸庣儤绂掗崷顓犵＝闁稿本姘ㄥ瓭闂佺懓鍟跨换姗€鐛崼銉ノ╅柍鍝勫€稿▓鎴濐渻閵堝棛澹勭紒鏌ョ畺瀵剟鍩€?*/

/* 闂備浇顕х€涒晠顢欓弽顓炵獥闁圭儤顨呯壕濠氭煙閻愵剚鐏遍柡鈧懞銉ｄ簻闁哄啫鍊甸幏锟犳煕鎼达繝鍙勯柟顔挎硾椤繈顢楅埀顒勬嚋瑜版帗鐓冪紓浣股戝畷灞句繆椤愩垹鏆欓柍钘夘槸椤繃顫戦弽銊︽殢闂傚倸鍊风粈浣革耿闁秵鍋￠柟鎯版楠炪垽鏌嶉崫鍕偓褰掑级閹间焦鈷掑ù锝囨嚀椤曟粎绱掔€ｎ偄娴柟顔芥そ閹磭绮斿鐢縜sk 闂傚倸鍊风粈浣革耿闁秮鈧箓宕煎婵囨そ婵¤埖寰勭€ｎ亙鎮ｅ┑掳鍊х徊浠嬪疮椤愩倐鍋撳顒夋Ч闁靛洤瀚伴獮鎺戭吋閸ヮ亞鐛ラ梻浣侯焾閻燁亪宕堕妸褍骞堥梻浣告惈閸婁粙顢氳娣囧﹪鎼归崷顓狅紳閻庡箍鍎卞Λ娆撍夐崼銉︾厵妞ゆ牗鑹鹃弳锝団偓瑙勬礈閸犳牠銆佸▎鎾崇闁兼祴鏅涚紞鎺楁⒒閸屾瑧鍔嶉悗绗涘懐鐭欓柟杈惧瘜閺佸﹤鈹戞径宀婄唨e 闂傚倸鍊风粈渚€骞栭銈傚亾濮樺崬鍘寸€规洖缍婇獮搴ｇ驳鐎ｎ偅娅堥梻浣规偠閸庮垶宕濇惔銊ｂ偓鍛村蓟閵夛箑鈧爼鏌ｉ幇顏嗙シ婵＄偓鎮傞弻娑㈡倷閹殿喚鐓撻梺璇″枤閸忔ê顕ｉ弶鎴僵妞ゆ挆鍕ㄦ瀳缂傚倸鍊烽悞锕傘€冮崨鏉戠疇婵☆垵娅ｉ弳锕傛煥濠靛棭妲哥紒鐙呯秮閺岋絽螣閾忕櫢绱為梺鍝勬婵數鎹㈠☉娆愮秶闁告挆鍐ㄧ厒缂傚倷绀侀ˇ鏉款焽濞嗗繒鏆︽俊銈呮噺閻撶喖鏌ｉ幇顔剧瘈缂佸爼浜堕弻锝夊箻閹颁焦楔濠碘€冲级閸旀牕顭囪箛娑樼厸闁告劦浜為弳銉︿繆閻愵亜鈧牠宕归悡搴樻灃闁哄洢鍩勯弫鍌炲级閸稑濡跨紒鐘荤畺閺屾盯顢曢悩鎻掑濠电偞鍤崨顔兼瀾闂佺娉涢敃銈団偓姘煎櫍閸┿垽寮崼鐔封偓鐢告煥濠靛棝顎楁鐐寸墪闇夋繝濠傚暟缁夋椽鏌＄仦鍓ь灱缂佺姵鐩獮姗€鎳滈悽纰樺亾椤旂晫绡€缁剧増蓱椤﹪鏌涘▎蹇撴殻妤犵偛妫濆畷鐔碱敍閿濆棙娅撻梻浣风串缁蹭粙鎳熼鐐村€堕梺顒€绉甸埛?*/
static void Arm_StartStagedPose(uint8_t arm_mask, const volatile float pose[2][ARM_JOINT_COUNT])
{
    if (arm_mask == 0U || pose == NULL || br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t arm = 0U; arm < 2U; ++arm)
    {
        if ((arm_mask & (uint8_t)(1U << arm)) == 0U)
            continue;
        arm_debug_target_source[arm] = 1U;
        staged_pose_row[arm] = pose[arm];
        arm_target[arm][ARM_JOINT_SHOULDER] =
            Upper_ClampJointTarget(arm, ARM_JOINT_SHOULDER, pose[arm][ARM_JOINT_SHOULDER]);
    }
    osMutexRelease(br_mutex);
    staged_pose_mask = arm_mask;
    staged_pose_deadline = HAL_GetTick() + ARM_STAGED_SHOULDER_LEAD_MS;
}

/* 闂傚倸鍊风粈渚€骞夐敓鐘冲仭闁挎洖鍊归崑瀣繆閵堝懎鏆熼柣顓熸崌濮婃椽宕归鍛壉婵炲瓨鍤庨崐鏍ㄧ┍婵犲浂鏁嶆繝闈涙閹偛鈹戦纭疯含缂佺姵鐗犲璇测槈閵忕姷顔婇梺鍝勫€归娆撳汲椤撶偐鏀介柣姗嗗亜娴滈箖姊虹捄銊ユ灁濠殿喚鏁诲畷鏇烆吋婢跺鍘遍梺鍝勬储閸斿矂鎮橀悩瑁佺懓顭ㄩ崟顓犵暤闂佸疇妫勯ˇ鐢哥嵁濮椻偓椤㈡稑顫濋銏╂婵犵數濮烽弫鎼佸磻濞戙垺鍋嬮煫鍥ㄧ◤閳ь剙鍊块、娆撴倷椤掑缍楀┑鐐存綑閸氬顭囧▎鎴斿亾濮橆剦妯€闁哄矉缍佸顒勫垂椤旇棄鈧垶姊洪幐搴ｃ€掗柛鐘崇墵瀵鎮㈤搹鍦厯濠电偛妫涢崑鎾虫毄缂傚倸鍊风欢锟犳偂婢跺本宕叉繝闈涙閺嗭附鎱ㄥ鈧·鍌炲极閸愵喗鐓忛柛顐ｇ箖椤ョ娀鏌￠崱娆忊枅婵﹦绮幏鍛嫚閳ュ啿濡奸梻浣告憸婵敻銆冩繝鍌滄殾鐟滅増甯掓儫闂佸疇妗ㄩ懗鍫曀囬锔解拺闁硅偐鍋涢崝姗€鏌涢弬鎸庢拱闁诡垱姊圭换婵嬪磻椤栨粍鍤€妞ゎ厹鍔戝畷姗€鍩℃繝鍐跨礂婵犵數鍋涢顓熸叏閻㈢绠伴柟鍓佹櫕瀹撲線鏌熼悜妯诲婵℃彃銈搁弻銈夊垂濞戞瑦鐝栭梺閫炲苯澧い鏃€鐗犲畷浼村冀椤愶絽搴婇梺鐟扮摠缁诲秴銆掓繝姘厱閻忕偛澧介惌瀣倵濮樼厧澧撮柡灞剧洴楠炲洭宕楅崫銉ュ毈闂備礁鎼Λ妤冩崲濮椻偓瀵濡搁妷銏☆潔濠碘槅鍨甸崑鎰板礉椤栨稓绠鹃柡澶嬪灩濮ｇ偤鏌￠崨顖毿㈤柣?400ms 闂傚倸鍊风粈渚€骞夐敓鐘冲殞闁告挆鈧崑鎾斥槈閹烘挻鐝曟繛锝呮搐閿曨亪鐛弽銊﹀闁告稑顭Λ鐔兼⒒娴ｅ憡鎯堟い锔诲灦閹ê鈹戞繝搴㈡緰濠电姷鏁搁崑鐘诲箵椤忓棗绶ら柛鎾楀啫鐏婇柟鑲╄ˉ閸╂鎮滃Ο鑲╃槇闂佹悶鍎滈崪浣告暯婵犵數濮伴崹鐓庘枖濞戙垺鍋嬮柛鎰靛枛绾?*/
static void Arm_CancelStagedPose(void)
{
    staged_pose_mask = 0U;
}

/* 闂傚倸鍊风粈渚€宕ョ€ｎ剛鐭堥柟缁㈠枛閻ょ偓绻涢幋娆忕仼闁活厽顨堥幉鎼佸籍閸繄鐤囬梺缁樺姇閹碱偆澹曢崗鍏煎弿婵妫楁晶顔锯偓娈垮枟椤ㄥ﹤顫忓ú顏勫窛濠电姴鍟伴崢浠嬫⒑閸涘﹥鐓ョ紒澶嬫尦椤?ARM_STAGED_SHOULDER_LEAD_MS 闂傚倸鍊风粈渚€骞夐敓鐘冲殞濡わ絽鍟粈鍕煟閿濆懏婀版い顐ｆ礃缁绘繈妫冨☉鍗炲壈缂備讲鍋撻柛鎰典簴閸嬫捇鐛崹顔煎濠碘槅鍋呴〃鍡涘磿椤愶附鈷掑ù锝呮啞閸熺偤鏌ら崷顓炰壕缂佽桨绮欏顕€宕掑鍐ㄨЕ闂備礁婀遍搹搴ㄥ窗閺嶎偆涓嶉柕澶嗘櫆閻撶喖鏌ｉ弬鎸庡暈缂佹儼灏欓幉鎼佸箥椤斿皷鏋呴梺鍝勮閸婃繂鐣烽锕€绀嬫い鎰枎娴滄儳顪冪€ｎ亝鎹ｉ柛妤佸哺閹妫冨☉娆忔殘闁诲繐绻愰柊锝咁潖濞差亜鍨傛い鏇炴噹閸撲即姊洪幇浣风敖闁轰礁顭峰璇测槈閵忕姷顔婇梺鍦亾閸撴艾螞閸℃せ鏀介柣鎰硾缁憋箓鏌涘Δ鈧崯鍧楊敋閿濆棛顩烽悗锝庝簽閸婄偤姊洪幐搴㈢叆濠⒀嗘閻☆厽绻濋悽闈浶ｆい鏃€鐗犲畷鏉库槈閵忊剝娅㈤梺闈涱槴閺呮盯鎮?*/
static void Arm_ServiceStagedPose(void)
{
    uint8_t arm_mask;

    if (staged_pose_mask == 0U || (int32_t)(HAL_GetTick() - staged_pose_deadline) < 0)
        return;
    arm_mask = staged_pose_mask;
    staged_pose_mask = 0U;
    if (br_mutex == NULL)
        return;
    osMutexAcquire(br_mutex, osWaitForever);
    for (uint8_t arm = 0U; arm < 2U; ++arm)
    {
        if ((arm_mask & (uint8_t)(1U << arm)) == 0U || staged_pose_row[arm] == NULL)
            continue;
        arm_debug_target_source[arm] = 1U;
        for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
        {
            if (joint == ARM_JOINT_ROTATION)
                continue;
            arm_target[arm][joint] = staged_pose_row[arm][joint];
        }
    }
    osMutexRelease(br_mutex);
}

static void Arm_StartPowerOnZeroing(void)
{
    static bool completed;

    if (completed || !m2006_larm.received || !rs01_rarm.feedback_valid)
        return;

    M2006_ResetSoftwareZero(&m2006_larm);
    RS01_StartMechanicalZeroCalibration(&rs01_rarm);
    completed = true;
}

static void Arm_ResetSoftwareZeros(void)
{
    M2006_ResetSoftwareZero(&m2006_larm);
}

static void Arm_RequestAllJointMechanicalZeros(void)
{
    unsigned arm;
    unsigned joint;
    for (arm = 0U; arm < 2U; ++arm)
    {
        arm_zero_calibration_started[arm] = true;
        if (arm == ARM_RARM_INDEX)
            arm_joint_zero_calibration[arm][ARM_JOINT_ROOT] = 1U;
        for (joint = ARM_JOINT_SHOULDER; joint <= ARM_JOINT_ROTATION; ++joint)
            arm_joint_zero_calibration[arm][joint] = 1U;
    }
}

static void Arm_ClearArmTargets(void)
{
    if (br_mutex != NULL)
    {
        osMutexAcquire(br_mutex, osWaitForever);
        memset((void *)arm_target, 0, sizeof(arm_target));
        osMutexRelease(br_mutex);
    }
    else
        memset((void *)arm_target, 0, sizeof(arm_target));
}
static void Arm_DisablePayloadCompensation(void)
{
    gpio_pd5 = 0U;
}

static void Arm_DisableRemoteIK(void)
{
    Upper_SetArmIKJog(0U, 0U, 0U);
    Upper_SetArmIKEnabled(0U, false);
    Upper_SetArmIKEnabled(1U, false);
}
static void Arm_EnableRemoteIK(void)
{
    Upper_SetArmIKEnabled(0U, arm_enable != 0U);
    Upper_SetArmIKEnabled(1U, arm_enable != 0U);
}

static bool Arm_DualPoseReached(const volatile float pose[2][ARM_JOINT_COUNT])
{
    static const volatile float (*last_pose)[ARM_JOINT_COUNT];
    static uint32_t start_tick;
    static bool timer_started;
    uint32_t now;

    for (uint8_t arm = 0U; arm < 2U; ++arm)
        for (uint8_t joint = ARM_JOINT_ROOT; joint <= ARM_JOINT_WRIST; ++joint)
            if (fabsf(arm_feedback_angle[arm][joint] - pose[arm][joint]) > ARM_REACH_TOLERANCE_DEG)
            {
                now = HAL_GetTick();
                if (!timer_started || last_pose != pose)
                {
                    last_pose = pose;
                    start_tick = now;
                    timer_started = true;
                }
                if ((uint32_t)(now - start_tick) >= ARM_POSE_REACH_TIMEOUT_MS)
                {
                    timer_started = false;
                    return true;
                }
                return false;
            }

    timer_started = false;
    return true;
}

void Arm_StartXarmPd13Transition(void)
{
    Arm_ApplyDualElbowPose(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]);
    xarm_pd13_elbow_pending = true;
    xarm_pd13_elbow_deadline = HAL_GetTick() + 200U;
    xarm_pd13_4_shoulder_pending = false;
    dual_pose_sequence = 1U;
    dual_pose_sequence_stage = 0U;
}

void Arm_StartXarmPd13FinalPose(void)
{
    xarm_pd13_hold_before_final = false;
    dual_pose_sequence = 1U;
    dual_pose_sequence_stage = 6U;
}

void Arm_StartXarmPd13Pose4Only(void)
{
    xarm_pd13_hold_before_final = true;
    Arm_ApplyDualShoulderPose(xarm_pose_pd13_3[ARM_LARM_INDEX], xarm_pose_pd13_3[ARM_RARM_INDEX]);
    xarm_pd13_4_shoulder_pending = true;
    xarm_pd13_4_shoulder_deadline = HAL_GetTick() + ARM_PD13_SHOULDER_LEAD_MS;
    dual_pose_sequence = 1U;
    dual_pose_sequence_stage = 4U;
}

uint8_t Arm_IsXarmPd13TransitionActive(void)
{
    return dual_pose_sequence != 0U ? 1U : 0U;
}

static void Arm_UpdateDualPoseSequence(void)
{
    if (dual_pose_sequence != 1U)
        return;

    if (dual_pose_sequence_stage == 0U && xarm_pd13_elbow_pending &&
        (int32_t)(HAL_GetTick() - xarm_pd13_elbow_deadline) >= 0)
    {
        Arm_ApplyDualPosePreserveRotation(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]);
        xarm_pd13_elbow_pending = false;
        dual_pose_sequence_stage = 1U;
    }
    else if (dual_pose_sequence_stage == 1U && Arm_DualPoseReached(xarm_pose_pd13))
    {
        Arm_ApplyDualPosePreserveRotation(xarm_pose_pd13_1[ARM_LARM_INDEX], xarm_pose_pd13_1[ARM_RARM_INDEX]);
        dual_pose_sequence_stage = 2U;
    }
    else if (dual_pose_sequence_stage == 2U &&
             Arm_DualPoseReached(xarm_pose_pd13_1))
    {
        Arm_ApplyDualPosePreserveRotation(xarm_pose_pd13_2[ARM_LARM_INDEX],
                          xarm_pose_pd13_2[ARM_RARM_INDEX]);
        dual_pose_sequence_stage = 3U;
    }
    else if (dual_pose_sequence_stage == 3U && Arm_DualPoseReached(xarm_pose_pd13_2))
    {
        xarm_pd13_4_shoulder_pending = true;
        xarm_pd13_4_shoulder_deadline = HAL_GetTick() + ARM_PD13_SHOULDER_LEAD_MS;
        dual_pose_sequence_stage = 4U;
    }
    else if (dual_pose_sequence_stage == 4U && xarm_pd13_4_shoulder_pending &&
             (int32_t)(HAL_GetTick() - xarm_pd13_4_shoulder_deadline) >= 0)
    {
        Arm_ApplyDualShoulderPose(xarm_pose_pd13_3[ARM_LARM_INDEX], xarm_pose_pd13_3[ARM_RARM_INDEX]);
        xarm_pd13_4_shoulder_pending = false;
        dual_pose_sequence_stage = 5U;
    }
    else if (dual_pose_sequence_stage == 5U)
    {
        Arm_ApplyDualPosePreserveRotation(xarm_pose_pd13_4[ARM_LARM_INDEX], xarm_pose_pd13_4[ARM_RARM_INDEX]);
        dual_pose_sequence_stage = 6U;
    }
    else if (dual_pose_sequence_stage == 6U && Arm_DualPoseReached(xarm_pose_pd13_4))
    {
        dual_pose_sequence = 0U;
        dual_pose_sequence_stage = 0U;
        xarm_pd13_4_shoulder_pending = false;
    }
}
static void Arm_ProcessRemote(const send_to_arm_t *status)
{
    static uint16_t previous_keys;
    static bool previous_keys_valid;
    static uint8_t pd14_11_index = 1U;
    static uint8_t pd14_10_index;
    static uint8_t pd15_11_index;
    static uint8_t pd13_11_by_arm[2];
    static uint8_t pd13_wait_gpio_low[2];
    static uint8_t pd14_11_by_arm[2] = {1U, 1U};
    static uint8_t pd15_11_by_arm[2];
    static uint8_t pd15_10_index;
    static uint8_t pd13_10_index;
    static uint8_t pa11_rotation_index;
    static uint8_t previous_pa4;
    static bool previous_pa4_valid;
    static bool previous_pose_mode_valid;
    static bool previous_pa6_low_mode;
    static bool previous_pa5_low_mode;
    static bool previous_mode_valid;
    static uint8_t guangdian_candidate, guangdian_stable, guangdian_count, guangdian_action;
    static bool guangdian_mode_active, guangdian_interrupted;
    uint16_t current_keys, pressed_keys;
    uint8_t current_pa4;
    bool pa5_low_mode;
    if (status == NULL)
        return;

    if (PC3 != 0U)
    {
        previous_keys_valid = false;
        previous_mode_valid = false;
        previous_pose_mode_valid = false;
        dual_pose_sequence = 0U;
        dual_pose_sequence_stage = 0U;
        Arm_CancelStagedPose();
        Upper_SetArmIKJog(0U, 0U, 0U);
        return;
    }

    current_pa4 = (uint8_t)((status->remote.switch_state >> 2U) & 1U);
    if (previous_pa4_valid && current_pa4 != previous_pa4)
    {
        Arm_ResetSoftwareZeros();
        Arm_RequestAllJointMechanicalZeros();
        Arm_ClearArmTargets();
    }
    previous_pa4 = current_pa4;
    previous_pa4_valid = true;
    current_keys = (uint16_t)status->remote.key[0] | ((uint16_t)(status->remote.key[1] & 1U) << 8);
    bool pa6_low_mode = ((status->remote.switch_state & (1U << 0U)) != 0U);
    if (!previous_keys_valid)
    {
        previous_keys = current_keys;
        previous_keys_valid = true;
        return;
    }
    pressed_keys = (uint16_t)(current_keys & (uint16_t)~previous_keys);
    pa5_low_mode = ((status->remote.switch_state & (1U << 1U)) != 0U);

    /* PA6 濠?+ PA5 濠电姷鏁搁崑鐘诲箵椤忓棗绶ゅù鐘差儏缁€鍕煟閿濆懏婀版い顐ｆ礀闇夐柛蹇撳悑缂嶆垹绱掗埀顒勫磼濮樿偐鍞甸柣鐘烘閸庛倕锕㈡导瀛樼厸闁糕€崇箲濞呭﹪鏌＄仦鍓р槈闁宠楠歌灒闁革富鍘惧▔鍨攽閻愬樊鍤熷┑顔炬暩缁瑩骞嬮敐鍥︾綍闂傚倷绶氶埀顒傚仜閼活垱鏅堕鈧Λ浣瑰緞閹邦厼鈧敻鏌ㄥ┑鍡樺櫣妞わ絽纾槐鎺楀焵椤掑嫬绀嬫い鏍ㄧ▓閹锋椽姊洪崷顓犲笡閻㈩垱顨嗗鍕礋椤栨稓鍘?+ 婵犵數濮烽弫鎼佸磻閻愬搫鍨傞柣銏犳啞閸嬪鈹戦悩鎻掓殲闁告瑥绻橀弻娑㈩敃閻樻彃濮曢梺鍝勬媼閸撴瑩鈥﹂崸妤佸殝闁汇垻鍋ｉ埀顒佸笧缁辨帡鍩€椤掍礁绶炲┑鐐靛亾椤秹姊虹憴鍕姢缁剧虎鍘介弲銉╂⒒娴ｅ摜锛嶉柟铏尵缁棃鎮烽幍顔芥濠电娀娼ч鍛劔闂備線娼ч悧鍡椢涘Δ浣瑰劅濠电姴鍟扮粻楣冨级閸繂鈷旂紒瀣帛缁绘盯宕ｆ径濠勪患缂備浇浜崑銈呯暦閵娾晩鏁婇柦妯侯槸娴?闂傚倷鑳堕幊鎾诲触鐎ｎ亶鐒芥繛鍡樺灦瀹曟煡鏌熼悧鍫熺凡闁搞劌鍊归妵鍕疀閹捐泛顤€闂?     * 闂傚倷娴囧畷鍨叏閺夋嚚娲閵堝懐锛熼梺鑹板濞夋盯寮抽悙鐑樼厽閹兼番鍩勯崯蹇涙煕閻樺磭澧遍柟骞垮灲楠炴帡骞嬮弮鈧悘渚€姊洪悷閭﹀殶闁稿鍋為崚濠勨偓鐢电《閸嬫捇鐛崹顔煎闂佺懓寮堕惄顖炪€佸鈧慨鈧柣妯活問閸炶泛鈹戦悩顔肩伇闁糕晜鐗犲畷婵嬪冀椤撶偞杈堝┑鐐村灟閸ㄦ椽宕戦敐鍥ㄥ枑闁哄啫鐗勯埀顒€鍊块弫鍌炲礈瑜忛悾鍫曟⒑閸涘﹦鈯曟繛鍏肩懃铻?else if 闂傚倸鍊风粈渚€骞夐敍鍕殰闁圭儤鍤﹀☉妯锋瀻闁规崘娅曢悗顒€顪冮妶鍡樼５闁稿鎹囬弻鈩冩媴閸濄儛褏鈧娲滈崗妯肩槵?3 闂傚倸鍊风粈渚€骞夐敓鐘茬鐟滅増甯掗崹鍌炴煟濡も偓閻楀﹪宕?xarm 濠电姷鏁搁崑娑㈡偤閵娧冨灊鐎广儱鎷嬪鏍喐閻楀牆淇柡浣告閺岋綁骞囬鍌涙喖闂佺娴烽崰鏍偂椤愶箑鐐婇柕濠忕畱绾板秹姊虹拠鑼闁荤啿鏅犲濠氬Ω閵夈垺顫嶅┑顔筋殔濡瑨鍊撮梻?*/
    if (!pa6_low_mode && pa5_low_mode)
    {
        uint8_t sample = (uint8_t)WUSESHI_JIGUANG;
        uint16_t other_pressed_keys = (uint16_t)(pressed_keys & (uint16_t)~(1U << 5));
        if (other_pressed_keys != 0U)
        {
            guangdian_mode_active = false;
            guangdian_interrupted = true;
            guangdian_action = 0U;
        }
        else if ((pressed_keys & (1U << 5)) != 0U)
        {
            guangdian_mode_active = true; guangdian_interrupted = false;
            guangdian_candidate = sample; guangdian_stable = sample;
            guangdian_count = 0U; guangdian_action = 0U;
        }
        else if (!guangdian_mode_active && !guangdian_interrupted)
        {
            guangdian_mode_active = true; guangdian_candidate = sample;
            guangdian_stable = sample; guangdian_count = 0U; guangdian_action = 0U;
        }
        if (guangdian_mode_active && !guangdian_interrupted)
        {
            if (sample != guangdian_candidate) { guangdian_candidate = sample; guangdian_count = 1U; }
            else if (guangdian_count < 3U) guangdian_count++;
            if (guangdian_count >= 3U && guangdian_stable == 0U && guangdian_candidate != 0U)
            {
                guangdian_stable = guangdian_candidate;
                guangdian_action = 2U;
                arm_photo_triggered = 1U;
                arm_photo_edge_count++;
            }
            else if (guangdian_count >= 3U && guangdian_stable != guangdian_candidate)
            {
                guangdian_stable = guangdian_candidate;
                if (guangdian_stable == 0U)
                    arm_photo_triggered = 0U;
            }
            else if (guangdian_count >= 3U && guangdian_action == 0U && guangdian_stable == 0U)
                guangdian_action = 1U;
        }
    }

    if (!pa6_low_mode && pa5_low_mode && dual_pose_sequence == 1U &&
        (pressed_keys & (uint16_t)~((1U << 0) | (1U << 2) | (1U << 6) | (1U << 7) | (1U << 8))) != 0U)
    {
        dual_pose_sequence = 0U;
        dual_pose_sequence_stage = 0U;
    }

    if (previous_mode_valid &&
        (previous_pa6_low_mode != pa6_low_mode ||
         previous_pa5_low_mode != pa5_low_mode))
    {
        arm_remote_select = 0U;
        dual_pose_sequence = 0U;
        dual_pose_sequence_stage = 0U;
        pd14_11_index = 0U;
        pd15_11_index = 0U;
        pd13_10_index = 0U;
        pd14_10_index = 0U;
        pd15_10_index = 0U;
        pa11_rotation_index = 0U;
        dual_pose_sequence = 0U;
        dual_pose_sequence_stage = 0U;
        Arm_CancelStagedPose();
    }

    if (previous_mode_valid && previous_pa6_low_mode && previous_pa5_low_mode && !(pa6_low_mode && pa5_low_mode))
        Arm_DisableRemoteIK();
    if (pa6_low_mode && pa5_low_mode &&
        (!previous_mode_valid || !previous_pa6_low_mode || !previous_pa5_low_mode))
    {
        arm_low_low_mode_enable = 0U;
        Arm_SeedIKTargetFromFeedback(Arm_SelectedRemoteArm());
        Arm_EnableRemoteIK();
    }
    previous_mode_valid = true;

    if (!pa6_low_mode &&
        (!previous_pose_mode_valid || previous_pa6_low_mode != pa6_low_mode))
    {
        memset(pd13_11_by_arm, 0, sizeof(pd13_11_by_arm));
        memset(pd13_wait_gpio_low, 0, sizeof(pd13_wait_gpio_low));
        pd14_11_index = 0U;
        pd15_11_index = 0U;
    }
    previous_pa6_low_mode = pa6_low_mode;
    previous_pa5_low_mode = pa5_low_mode;
    previous_pose_mode_valid = true;
    if (pa6_low_mode && pa5_low_mode)
    {
        uint8_t arm = Arm_SelectedRemoteArm();
        if (pressed_keys & (1U << 0))
        {
            arm_remote_select ^= 1U;
            arm = Arm_SelectedRemoteArm();
            Upper_RequestArmIKHold(arm);
        }
        if (pressed_keys & (1U << 1))
        {
            arm_ik_vertical_enabled[arm] ^= 1U;
        }
        /* PD12 controls the total arm enable and synchronizes IK in this mode only.
         */
        if (pressed_keys & (1U << 2))
        {
            arm_enable ^= 1U;
            Arm_EnableRemoteIK();
        }
        /* IK jog keys in manual mode are level-controlled.
         * PD3/PD6 drive X-, X+, and PD5/PD7 drive Y-, Y+.
         * The former PD15 (Z jog) function is kept on PD4. */
        uint8_t positive_axes = 0U, negative_axes = 0U;
        if ((current_keys & (1U << 6)) != 0U)
            positive_axes |= (uint8_t)(1U << 0);
        if ((current_keys & (1U << 3)) != 0U)
            negative_axes |= (uint8_t)(1U << 0);
        if ((current_keys & (1U << 7)) != 0U)
            positive_axes |= (uint8_t)(1U << 1);
        if ((current_keys & (1U << 5)) != 0U)
            negative_axes |= (uint8_t)(1U << 1);

        /* PD4 replaces the former PD15 Z-axis direction-toggle key. */
        if ((pressed_keys & (1U << 4)) != 0U)
        {
            arm_ik_target_direction[arm][2] =
                (int8_t)-arm_ik_target_direction[arm][2];
            pd14_11_index = 0U;
        }
        if ((current_keys & (1U << 4)) != 0U)
        {
            if (arm_ik_target_direction[arm][2] > 0)
                positive_axes |= (uint8_t)(1U << 2);
            else
                negative_axes |= (uint8_t)(1U << 2);
        }
        Upper_SetArmIKJog(arm, positive_axes, negative_axes);
        if (pressed_keys & (1U << 6))
            arm_ik_second_rs00_prefer_small[arm] ^= 1U;
        if (pressed_keys & (1U << 7))
        {
            float rotation_base;
            if (pa11_rotation_index == 0U)
            {
                rotation_base = 90.0f; pa11_rotation_index = 1U;
            }
            else if (pa11_rotation_index == 1U)
            {
                rotation_base = 180.0f; pa11_rotation_index = 2U;
            }
            else
            {
                rotation_base = 0.0f; pa11_rotation_index = 0U;
            }
            Upper_SetArmIKRotationBase(arm, rotation_base);
            arm_target[arm][ARM_JOINT_ROTATION] = Arm_RotationCommand(arm, rotation_base);
        }
        /* PA12/K8: no action in this mode. The key edge is still decoded into
         * pressed_keys bit 8 so the function can be filled in later. */
        if (pressed_keys & (1U << 8))
        {
        }

        previous_keys = current_keys;
        return;
    }

    if (!pa6_low_mode && (pressed_keys & (1U << 0)) != 0U)
    {
        arm_remote_select ^= 1U;
        pd14_11_index = 0U;
        pd15_11_index = 0U;
        pa11_rotation_index = 0U;
    }
    if (!pa6_low_mode && (pressed_keys & (1U << 2)) != 0U)
    {
        arm_enable ^= 1U;
    }
    if (!pa6_low_mode && !pa5_low_mode)
    {
        uint8_t arm = Arm_SelectedRemoteArm();
        if ((pressed_keys & (uint16_t)~((1U << 0) | (1U << 1))) != 0U)
            Arm_CancelStagedPose();
        if ((pressed_keys & (1U << 3)) != 0U)
        {
            if (pd13_wait_gpio_low[arm] != 0U)
            {
                pd13_wait_gpio_low[arm] = 0U;
                pd13_11_by_arm[arm] = 0U;
                if (arm == ARM_LARM_INDEX)
                    gpio_pd5 = 1U;
                Arm_ApplyRemotePose(arm_pose_pd13, true);
                pd15_11_by_arm[arm] = 0U;
            }
            else if (pd13_11_by_arm[arm] == 0U)
            {
                if (arm == ARM_LARM_INDEX)
                    gpio_pd5 = 1U;
                Arm_ApplyRemotePose(arm_pose_pd13, true);
            }
            else if (pd13_11_by_arm[arm] == 1U)
            {
                Arm_ApplyRemotePose(arm_pose_pd13_1, true);
                pd13_wait_gpio_low[arm] = 1U;
            }
            pd13_11_by_arm[arm] = (pd13_11_by_arm[arm] == 0U) ? 1U : 0U;
            pd15_11_by_arm[arm] = 0U;
        }
        if ((pressed_keys & (1U << 4)) != 0U)
        {
            Arm_StartStagedPose((uint8_t)(1U << arm), arm_pose_pd14);
            pd13_11_by_arm[arm] = 0U;
            pd13_wait_gpio_low[arm] = 0U;
            pd15_11_by_arm[arm] = 0U;
        }
        if (pd13_wait_gpio_low[arm] != 0U)
        {
            bool gpio_low = (arm == ARM_LARM_INDEX) ? (gpio_pd5 == 0U) : (gpio_pc11 != 0U);
            if (gpio_low)
            {
                Arm_ApplyRemotePose(arm_pose_pd13_2, true);
                pd13_wait_gpio_low[arm] = 0U;
                pd13_11_by_arm[arm] = 0U;
            }
        }
        if ((pressed_keys & (1U << 5)) != 0U)
        {
            if (pd15_11_by_arm[arm] == 0U)
            {
                Arm_ApplyRemotePose(arm_pose_pd15, true);
            }
            else
            {
                Arm_ApplyRemotePose(arm_pose_pd15_1, true);
            }
            pd15_11_by_arm[arm] = (uint8_t)((pd15_11_by_arm[arm] + 1U) % 2U);
            pd13_11_by_arm[arm] = 0U;
            pd13_wait_gpio_low[arm] = 0U;
            pd14_11_by_arm[arm] = 0U;
        }
        if ((pressed_keys & (1U << 1)) != 0U)
        {
            /* 闂傚倸鍊烽懗鍫曗€﹂崼銏″床闁规壆澧楅崑瀣煕閳╁啫鎼稿ù婊冩贡閹叉悂寮捄銊︽濠电娀娼ч鍛劔闂備線娼ч…鍫ュ磿閺夊晝褍螖閸涱喒鎷虹紓浣割儓濞夋洜绮绘导瀛樼厽闁靛牆鎳忔径鍕?400ms闂傚倸鍊烽悞锔锯偓绗涘懐鐭欓柟杈鹃檮閸ゆ劖銇勯弽顐粶闁汇値鍣ｉ弻宥堫檨闁告挾鍠栧?Arm_ServiceStagedPose 闂傚倸鍊烽懗鍫曘€佹繝鍌楁灃婵炴垯鍨洪弲婵嬫煏閸繍妲搁柣顓燁殜閻擃偊宕堕妸褉濮囬梺缁樺浮缁犳牠寮婚弴鐔虹闁割煈鍠栨慨搴ㄦ偡濠婂嫬顥嬪┑鐐╁亾闂佸搫琚崐婵嗙暦椤愶箑绀嬫い鎰枎娴滄儳顪冪€ｎ亝鎹ｉ柛妤佸哺閹妫冨☉娆忔殘闁诲繐绻愰柊锝咁潖濞差亜鍨傛い鏇炴噹閸撲即姊洪幇浣风敖闁轰礁顭峰?0 濠电姷鏁搁崑鐘诲箵椤忓棗绶ら柣锝呯灱閻捇鏌＄仦璇插姎闁?*/
            Arm_StartStagedPose((uint8_t)(1U << arm), arm_pose_pd11);
            if (arm == ARM_LARM_INDEX)
                gpio_pd5 = 0U;
            pd13_11_by_arm[arm] = 0U;
            pd14_11_by_arm[arm] = 0U;
            pd13_wait_gpio_low[arm] = 0U;
            pd15_11_by_arm[arm] = 0U;
        }
    }
    else if (!pa6_low_mode && pa5_low_mode)
    {
        if ((pressed_keys & (uint16_t)~((1U << 0) | (1U << 1))) != 0U)
            Arm_CancelStagedPose();
        if ((pressed_keys & (1U << 3)) != 0U)
        {
            Arm_ApplyDualElbowPose(xarm_pose_pd13[ARM_LARM_INDEX], xarm_pose_pd13[ARM_RARM_INDEX]);
            xarm_pd13_elbow_pending = true;
            xarm_pd13_elbow_deadline = HAL_GetTick() + 200U;
            dual_pose_sequence = 1U;
            dual_pose_sequence_stage = 0U;
            pd13_10_index = 0U;
            pd14_10_index = 0U;
            pd15_10_index = 0U;
        }
        if ((pressed_keys & (1U << 4)) != 0U)
        {
            /* PD14 remains decoded but has no action in this mode. */
        }
        if ((pressed_keys & (1U << 5)) != 0U && (pressed_keys & (uint16_t)~(1U << 5)) == 0U)
        {
            guangdian_mode_active = true; guangdian_interrupted = false;
            guangdian_candidate = (uint8_t)WUSESHI_JIGUANG;
            guangdian_stable = guangdian_candidate; guangdian_count = 0U; guangdian_action = 0U;
            pd13_10_index = 0U; pd14_10_index = 0U;
            dual_pose_sequence = 0U; dual_pose_sequence_stage = 0U;
        }
        if ((pressed_keys & (1U << 1)) != 0U)
        {
            Arm_StartStagedPose((uint8_t)((1U << ARM_LARM_INDEX) | (1U << ARM_RARM_INDEX)), arm_pose_pd11);
            gpio_pd5 = 0U;
            pd13_10_index = 0U;
            pd14_10_index = 0U;
            pd15_10_index = 0U;
            dual_pose_sequence = 0U;
            dual_pose_sequence_stage = 0U;
        }
    }
    if (!pa6_low_mode)
    {
        if ((pressed_keys & (1U << 6)) != 0U)
        {
            if (gpio_pd0 == gpio_pd11)
            {
                gpio_pd0 = 1U; gpio_pd11 = 0U;
                pa8_pulse_active = 0U;
            }
            else
            {
                gpio_pd0 ^= 1U; gpio_pd11 ^= 1U;
                if (gpio_pd11 != 0U)
                {
                    pa8_pulse_deadline = HAL_GetTick() + ARM_PAIR_PULSE_MS;
                    pa8_pulse_active = 1U;
                }
                else
                {
                    pa8_pulse_active = 0U;
                }
            }
        }
        if ((pressed_keys & (1U << 7)) != 0U)
        {
            uint8_t arm = Arm_SelectedRemoteArm();
            if (pa11_rotation_index == 0U) { arm_target[arm][ARM_JOINT_ROTATION] = 90.0f; pa11_rotation_index = 1U; }
            else if (pa11_rotation_index == 1U) { arm_target[arm][ARM_JOINT_ROTATION] = 180.0f; pa11_rotation_index = 2U; }
            else { arm_target[arm][ARM_JOINT_ROTATION] = 0.0f; pa11_rotation_index = 0U; }
        }
        if ((pressed_keys & (1U << 8)) != 0U)
        {
            if (gpio_pc11 == gpio_pc10)
            {
                gpio_pc11 = 1U; gpio_pc10 = 0U;
                pa12_pulse_active = 0U;
            }
            else
            {
                gpio_pc11 ^= 1U; gpio_pc10 ^= 1U;
                if (gpio_pc10 != 0U)
                {
                    pa12_pulse_deadline = HAL_GetTick() + ARM_PAIR_PULSE_MS;
                    pa12_pulse_active = 1U;
                }
                else
                {
                    pa12_pulse_active = 0U;
                }
            }
        }
    }
    previous_keys = current_keys;
}
void Arm_Task(void *argument)
{
    uint32_t next = osKernelGetTickCount();
    send_to_arm_t latest_status;
    bool latest_status_valid = false;
    (void)argument;
    for (;;)
    {
        send_to_arm_t received_status;
        if (osMessageQueueGet(Arm_QueueHandle, &received_status, NULL, 0U) == osOK)
        {
            latest_status = received_status;
            latest_status_valid = true;
        }
        if (latest_status_valid)
            Arm_ProcessRemote(&latest_status);
        Arm_ServiceOutputPairs();
        Arm_UpdateDualPoseSequence();
        Arm_ServiceStagedPose();
        Upper_Service(HAL_GetTick());
        Arm_StartPowerOnZeroing();
        Arm_LinkTxService(HAL_GetTick());
        next += (osKernelGetTickFreq() * 2U + 999U) / 1000U;
        if (osDelayUntil(next) != osOK)
            next = osKernelGetTickCount();
    }
}

static uint16_t arm_link_seq;
static uint32_t arm_link_last_ms;
static uint8_t arm_link_frame[ARM_LINK_FRAME_MAX];

static uint16_t Arm_LinkCrc16(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFu;
    uint32_t i, bit;

    for (i = 0u; i < len; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (bit = 0u; bit < 8u; bit++)
        {
            if ((crc & 0x8000u) != 0u)
            {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static int16_t Arm_LinkCentiDeg(float deg)
{
    float value = deg * 100.0f;

    if (value > 32767.0f)
    {
        value = 32767.0f;
    }
    else if (value < -32767.0f)
    {
        value = -32767.0f;
    }
    return (int16_t)lroundf(value);
}

void Arm_LinkTxService(uint32_t now_ms)
{
    uint32_t index = 0u;
    uint32_t arm, joint;
    uint16_t crc;

    if ((uint32_t)(now_ms - arm_link_last_ms) < ARM_LINK_PERIOD_MS)
    {
        return;
    }
    if (huart10.gState != HAL_UART_STATE_READY)
    {
        return; /* 濠电姷鏁搁崑鐐哄垂閸洖绠伴柟闂寸劍閺呮繈鏌ㄥ┑鍡樺窛闁告宀搁幃妤呮濞戞瑥鏆堥梺鍝勬缁酣骞夐幖浣哥闁绘ê鍟挎惔濠囨⒑閸濆嫭鍌ㄩ柛銊ョ秺楠炴垿宕奸弴鐔哄帾婵犵數鍋涢悘婵嬪礉濮樿京纾奸柛娆忣槹閵囨繃鎱ㄦ繝鍐┿仢妞ゃ垺娲熼弫宥夊礋椤撶姵鎲ｇ紓鍌氬€峰ù鍥ㄣ仈閸濄儲宕查柛鏇ㄥ灠缁犳煡鏌涢弴銊ュ箰闁稿鎹囧畷鐑筋敇閻愭劑鍎崇槐鎺楁偐瀹曞洤鈷岄梺鍝勭焿缁绘繂鐣锋總鍓叉晝闁靛繒濯鑺ヤ繆閻愵亜鈧牠宕濋弴銏犖ч柟闂寸閺嬩胶鈧箍鍎遍幊鎰板汲閸℃稒鐓曢柡鍥ュ妺缁ㄧ晫绱掓潏銊ュ摵婵﹨娅ｇ划娆戞崉閵娧屽敹缂傚倷绀侀ˇ閬嶅礂濮椻偓婵℃挳宕ㄩ幖顓熸櫇闂佹寧妫佸Λ鍕礈椤曗偓濮婃椽宕崟顓涙瀱闂佺顑呭Λ娆忣嚗閸曨垰绀嬫い鏍ㄧ〒閸?*/
    }
    arm_link_last_ms = now_ms;

    arm_link_frame[index++] = 0xAAu;
    arm_link_frame[index++] = 0x55u;
    arm_link_frame[index++] = 0x01u; /* 闂傚倸鍊烽懗鍓佸垝椤栫偑鈧啴宕ㄧ€涙ê浜辨繝鐢靛Т閸嬪﹪鎳?*/
    arm_link_frame[index++] = 0x01u; /* 缂傚倸鍊搁崐椋庢閿熺姴纾诲鑸靛姦閺佸鎲搁弮鍫濈畺婵°倕鎳忛崐濠氭煠閹帒鍔滄繛鍛墪閳规垿顢欓弬銈勭返闂佸憡鎸婚悷銊╁Φ閹扮増鍋愮紓浣诡焽閸橀箖姊洪崨濠勭畵閻庢凹鍓熼崺鈧い鎴ｆ硶閻瑩鏌ㄥ┑鍫濅粶閾绘牕霉閿濆洦鍤€闁?*/
    arm_link_frame[index++] = (uint8_t)(arm_link_seq & 0xFFu);
    arm_link_frame[index++] = (uint8_t)((arm_link_seq >> 8) & 0xFFu);
    arm_link_frame[index++] = (uint8_t)ARM_LINK_PAYLOAD_LEN;
    arm_link_frame[index++] = ARM_LINK_MASK;

    for (arm = 0u; arm < 2u; arm++)
    {
        for (joint = 0u; joint < (uint32_t)ARM_JOINT_COUNT; joint++)
        {
            uint16_t raw = (uint16_t)Arm_LinkCentiDeg(arm_feedback_angle[arm][joint]);
            arm_link_frame[index++] = (uint8_t)(raw & 0xFFu);
            arm_link_frame[index++] = (uint8_t)((raw >> 8) & 0xFFu);
        }
    }

    crc = Arm_LinkCrc16(&arm_link_frame[2], 5u + ARM_LINK_PAYLOAD_LEN);
    arm_link_frame[index++] = (uint8_t)(crc & 0xFFu);
    arm_link_frame[index++] = (uint8_t)((crc >> 8) & 0xFFu);

    arm_link_seq++;
    (void)HAL_UART_Transmit_IT(&huart10, arm_link_frame, (uint16_t)index);
}
