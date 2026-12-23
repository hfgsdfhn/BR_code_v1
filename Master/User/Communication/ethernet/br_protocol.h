#ifndef BR_PROTOCOL_H
#define BR_PROTOCOL_H

/* BR 小电脑 <-> MCU 以太网协议的唯一实现，帧格式标准见同目录 status_udp_protocol.md。
 * 本文件是纯 C：不引 HAL、不读系统时钟，毫秒时间一律由调用方传入，
 * 所以整套解码与位姿状态机可以在 x86 上用 gcc 跑宿主单测（test/test_br_protocol.c）。 */

#include <stdint.h>
#include "../../Driver/Verison/Camera.h"

/* 帧头 10 字节：Magic(2) Version(1) Type(1) Sequence(4) PayloadLength(2)，全部大端；
 * 帧尾 4 字节 CRC-32；帧长 = 14 + PayloadLength。 */
#define BR_HDR_MAGIC0           0x42U   /* 'B' */
#define BR_HDR_MAGIC1           0x52U   /* 'R' */
#define BR_HDR_VERSION          0x01U
#define BR_HDR_SIZE             10U
#define BR_CRC_SIZE             4U
#define BR_FRAME_OVERHEAD       (BR_HDR_SIZE + BR_CRC_SIZE)   /* 14 */

/* 0x01 链路测试 N=0；0x02 关节反馈 N=25；0x03 车体位姿 N=24。
 * 三种类型的载荷长度都写死：长度字段与帧长不符就按格式错丢掉，不做兼容猜测。 */
#define BR_TYPE_LINK_TEST       0x01U
#define BR_TYPE_JOINT_FEEDBACK  0x02U
#define BR_TYPE_POSE            0x03U
#define BR_TYPE_SKY             0x04U
#define BR_TYPE_BLOCK           0x05U

#define BR_LINK_TEST_PAYLOAD    0U
#define BR_JOINT_FEEDBACK_PAYLOAD 25U
#define BR_POSE_PAYLOAD         24U
#define BR_SKY_PAYLOAD          26U
#define BR_BLOCK_PAYLOAD        25U
#define BR_POSE_FRAME_SIZE      (BR_FRAME_OVERHEAD + BR_POSE_PAYLOAD)   /* 38 */

/* 收包缓冲 2048 字节，这里限一个帧上限 14+256：
 * 超出的数据报不可能是本协议的帧，直接按 size 错丢掉，不必等 CRC。 */
#define BR_MAX_PAYLOAD          256U
#define BR_MAX_FRAME_SIZE       (BR_FRAME_OVERHEAD + BR_MAX_PAYLOAD)

/* 校验顺序固定为 size -> magic -> version -> 长度字段 -> type -> 该类型定长 -> CRC，
 * 先便宜的后贵的；分类结果落到 g_br_pose 的 drop_crc / drop_format / drop_order。
 * ORDER 只由状态机给出（帧本身合法，但 pose_time_us 没有严格递增），不是解码错。 */
typedef enum
{
    BR_RESULT_OK = 0,
    BR_RESULT_ERR_SIZE,     /* 数据报不足 14 字节或超过 14+256，连帧头都装不下 */
    BR_RESULT_ERR_MAGIC,    /* 0..1 不是 42 52 */
    BR_RESULT_ERR_VERSION,  /* 2 不是 0x01 */
    BR_RESULT_ERR_LENGTH,   /* 长度字段与实际长度或该类型定长不符 */
    BR_RESULT_ERR_TYPE,     /* 3 不是 0x01/0x02/0x03 */
    BR_RESULT_ERR_CRC,      /* 尾部 CRC-32/ISO-HDLC 对不上 */
    BR_RESULT_ERR_ORDER     /* 状态机：pose_time_us <= 上次已接受的，重复或乱序 */
} br_result_t;

/* 通用帧头，payload 指进原数据报，不解引用、不拷贝。 */
typedef struct
{
    uint8_t        type;
    uint32_t       sequence;
    uint16_t       payload_len;
    const uint8_t *payload;
} br_frame_t;

/* 0x03 解出来的字段，单位与线上一致（mm / urad），不做浮点换算。 */
typedef struct
{
    uint8_t  type;
    uint32_t sequence;
    uint64_t pose_time_us;
    int32_t  x_mm;
    int32_t  y_mm;
    int32_t  z_mm;
    int32_t  yaw_urad;
} br_pose_frame_t;

/* 位姿状态，布局写死 96 字节，宿主 pyOCD 读 RAM 按下面的偏移解，字段顺序不许动。
 * 改布局必须同步改 layout_version 与 test/test_br_protocol.c 的 offsetof 校验。 */
typedef struct
{
    uint32_t magic;             /* +0  0x42525053（"BRPS"），读之前先核这个 */
    uint32_t layout_version;    /* +4  当前 1 */
    uint32_t valid;             /* +8  1: 500ms 内有新帧；0: 从未收到或已超时，x/y/z 是最后已知值 */
    int32_t  x_mm;              /* +12 */
    int32_t  y_mm;              /* +16 */
    int32_t  z_mm;              /* +20 */
    int32_t  yaw_urad;          /* +24 -pi..+pi，绕 +Z 逆时针为正 */
    uint32_t seq;               /* +28 最近接受帧的外层 Sequence */
    uint64_t pose_time_us;      /* +32 最近接受帧的测量时刻（ROS header.stamp） */
    uint32_t last_rx_ms;        /* +40 最近接受帧的 MCU 本机毫秒（osKernelGetTickCount） */
    uint32_t uptime_ms;         /* +44 本结构最近一次刷新的 MCU 毫秒，用于判断状态机还活着 */
    uint32_t accepted;          /* +48 已接受帧数 */
    uint32_t drop_crc;          /* +52 CRC 错 */
    uint32_t drop_order;        /* +56 pose_time_us 重复或乱序 */
    uint32_t drop_format;       /* +60 长度/Magic/版本/载荷长度/类型错 */
    uint32_t rate_mhz;          /* +64 实际接收频率，Hz*1000（1s 滑动窗口） */
    uint32_t stale_ms;          /* +68 距最近接受帧的毫秒数，从未收到为 0 */
    uint32_t link_test_frames;  /* +72 收到的 0x01 帧累计 */
    uint32_t src_ip;            /* +76 最近接受帧来源 IP，按大端拼（192.168.7.10 -> 0xC0A8070A） */
    uint32_t src_port;          /* +80 */
    int32_t  yaw_wrap_count;    /* +84 跨 +-pi 的累计圈数，逆时针加一，仅供显示 */
    uint32_t reserved0;         /* +88 固定 0 */
    uint32_t reserved1;         /* +92 固定 0 */
    /* 协议要求 MCU 解码后"除以倍率得到米和弧度"，下面四个就是换算后的 SI 值：
     * 用车体运动/控制的直接读这四个；上面的 mm/urad 只用于和线上原始值逐位对照。 */
    float    x_m;               /* +96  米 */
    float    y_m;               /* +100 米 */
    float    z_m;               /* +104 米 */
    float    yaw_rad;           /* +108 弧度，绕 +Z 逆时针为正 */
} br_pose_state_t;

#define BR_POSE_STATE_MAGIC     0x42525053UL
#define BR_POSE_LAYOUT_VERSION  2UL     /* 1: 96 字节只有 mm/urad；2: 追加 4 个 SI 浮点 */
#define BR_POSE_STATE_SIZE      112U
#define BR_POSE_TIMEOUT_MS      500U    /* BR 侧状态超 0.5s 不更新即判过期，与此阈值对齐 */
#define BR_RATE_BUCKET_MS       100U
#define BR_RATE_BUCKET_COUNT    10U     /* 10x100ms = 1s 窗口，与 BR 侧接收 Hz 同一口径 */

extern volatile br_pose_state_t g_br_pose;

/* CRC-32/ISO-HDLC：反射多项式 0xEDB88320，初值与末异或都是 0xFFFFFFFF。
 * 与 zlib.crc32 同值（"123456789" -> 0xCBF43926）。 */
uint32_t BR_Crc32(const uint8_t *data, uint32_t length);

/* 任意类型帧的通用校验+拆头。out 只在返回 OK 时可用。 */
br_result_t BR_Frame_Decode(const uint8_t *frame, uint32_t length, br_frame_t *out);

/* 0x03 专用：通用校验 + 字段大端解析，非 0x03 返回 BR_RESULT_ERR_TYPE。 */
br_result_t BR_Pose_Decode(const uint8_t *frame, uint32_t length, br_pose_frame_t *out);

/* 复位位姿状态（MAGIC/layout_version 保留），W5500 收包任务启动时调一次。 */
void BR_PoseState_Init(uint32_t now_ms);

/* 收一帧：按结果分类计数并更新 g_br_pose，重复/乱序不刷新位姿与接收时刻。
 * 调用方不必看返回值，但返回值能区分"链路测试帧"和"格式错"。 */
br_result_t BR_PoseState_Receive(uint32_t now_ms, const uint8_t *frame, uint32_t length,
                                 const uint8_t src_ip[4], uint16_t src_port);

/* 每轮收包后调一次：推频率窗口、判 500ms 超时、刷 uptime/stale。 */
void BR_PoseState_Poll(uint32_t now_ms);

#endif
