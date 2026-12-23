#include "br_protocol.h"

#include <stddef.h>

/* pyOCD 按符号地址直接读这块 RAM，所以既不能被优化掉也不能搬走：
 * used 属性保证 -Os/--gc-sections 下仍留在 .bss，符号名固定为 g_br_pose。 */
#if defined(__GNUC__) || defined(__ARMCC_VERSION) || defined(__CC_ARM)
#define BR_USED __attribute__((used))
#else
#define BR_USED
#endif

BR_USED volatile br_pose_state_t g_br_pose =
{
    .magic = BR_POSE_STATE_MAGIC,
    .layout_version = BR_POSE_LAYOUT_VERSION,
};

/* 布局断言：宿主读取器按固定偏移解，字段一动就必须同时改版本号和这里，否则读出来是错位的数。 */
typedef char br_check_size[(sizeof(br_pose_state_t) == BR_POSE_STATE_SIZE) ? 1 : -1];
typedef char br_check_magic[(offsetof(br_pose_state_t, magic) == 0) ? 1 : -1];
typedef char br_check_layout_version[(offsetof(br_pose_state_t, layout_version) == 4) ? 1 : -1];
typedef char br_check_valid[(offsetof(br_pose_state_t, valid) == 8) ? 1 : -1];
typedef char br_check_x[(offsetof(br_pose_state_t, x_mm) == 12) ? 1 : -1];
typedef char br_check_y[(offsetof(br_pose_state_t, y_mm) == 16) ? 1 : -1];
typedef char br_check_z[(offsetof(br_pose_state_t, z_mm) == 20) ? 1 : -1];
typedef char br_check_yaw[(offsetof(br_pose_state_t, yaw_urad) == 24) ? 1 : -1];
typedef char br_check_seq[(offsetof(br_pose_state_t, seq) == 28) ? 1 : -1];
typedef char br_check_pose_time[(offsetof(br_pose_state_t, pose_time_us) == 32) ? 1 : -1];
typedef char br_check_last_rx[(offsetof(br_pose_state_t, last_rx_ms) == 40) ? 1 : -1];
typedef char br_check_uptime[(offsetof(br_pose_state_t, uptime_ms) == 44) ? 1 : -1];
typedef char br_check_accepted[(offsetof(br_pose_state_t, accepted) == 48) ? 1 : -1];
typedef char br_check_drop_crc[(offsetof(br_pose_state_t, drop_crc) == 52) ? 1 : -1];
typedef char br_check_drop_order[(offsetof(br_pose_state_t, drop_order) == 56) ? 1 : -1];
typedef char br_check_drop_format[(offsetof(br_pose_state_t, drop_format) == 60) ? 1 : -1];
typedef char br_check_rate[(offsetof(br_pose_state_t, rate_mhz) == 64) ? 1 : -1];
typedef char br_check_stale[(offsetof(br_pose_state_t, stale_ms) == 68) ? 1 : -1];
typedef char br_check_link[(offsetof(br_pose_state_t, link_test_frames) == 72) ? 1 : -1];
typedef char br_check_src_ip[(offsetof(br_pose_state_t, src_ip) == 76) ? 1 : -1];
typedef char br_check_src_port[(offsetof(br_pose_state_t, src_port) == 80) ? 1 : -1];
typedef char br_check_yaw_wrap[(offsetof(br_pose_state_t, yaw_wrap_count) == 84) ? 1 : -1];
typedef char br_check_reserved0[(offsetof(br_pose_state_t, reserved0) == 88) ? 1 : -1];
typedef char br_check_reserved1[(offsetof(br_pose_state_t, reserved1) == 92) ? 1 : -1];
typedef char br_check_x_m[(offsetof(br_pose_state_t, x_m) == 96) ? 1 : -1];
typedef char br_check_y_m[(offsetof(br_pose_state_t, y_m) == 100) ? 1 : -1];
typedef char br_check_z_m[(offsetof(br_pose_state_t, z_m) == 104) ? 1 : -1];
typedef char br_check_yaw_rad[(offsetof(br_pose_state_t, yaw_rad) == 108) ? 1 : -1];
typedef char br_check_size[(sizeof(br_pose_state_t) == BR_POSE_STATE_SIZE) ? 1 : -1];

/* 跨 +-pi 判圈的窗口：跳变 4/3pi 以下只是正常转弯，8/3pi 以上是位姿被重置，都不算圈。 */
#define BR_YAW_WRAP_MIN_URAD    4188790L     /* 4/3 * pi * 1e6 */
#define BR_YAW_WRAP_MAX_URAD    8377580L     /* 8/3 * pi * 1e6 */

static uint32_t s_rate_bucket[BR_RATE_BUCKET_COUNT];
static uint32_t s_rate_index;
static uint32_t s_rate_start_ms;
static uint8_t  s_have_prev_yaw;

static uint32_t BR_ReadU32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static uint64_t BR_ReadU64(const uint8_t *p)
{
    return ((uint64_t)BR_ReadU32(p) << 32) | (uint64_t)BR_ReadU32(p + 4U);
}

static int32_t BR_ReadI32(const uint8_t *p)
{
    return (int32_t)BR_ReadU32(p);
}

uint32_t BR_Crc32(const uint8_t *data, uint32_t length)
{
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t i;
    uint8_t bit;

    /* 逐位算：帧最长 38 字节，500Hz 下 15 万次移位，550MHz 上可忽略，
     * 省掉 1KB 查表比省这点时间更值。 */
    for (i = 0U; i < length; i++)
    {
        crc ^= (uint32_t)data[i];
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 1U) != 0U)
            {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc ^ 0xFFFFFFFFUL;
}

static void BR_Pose_ParseFields(const br_frame_t *frame, br_pose_frame_t *out)
{
    const uint8_t *p = frame->payload;

    out->type = frame->type;
    out->sequence = frame->sequence;
    out->pose_time_us = BR_ReadU64(&p[0]);
    out->x_mm = BR_ReadI32(&p[8]);
    out->y_mm = BR_ReadI32(&p[12]);
    out->z_mm = BR_ReadI32(&p[16]);
    out->yaw_urad = BR_ReadI32(&p[20]);
}

br_result_t BR_Frame_Decode(const uint8_t *frame, uint32_t length, br_frame_t *out)
{
    uint16_t payload_len;
    uint8_t type;
    uint32_t expect_payload;
    uint32_t crc_calc;

    if ((length < BR_FRAME_OVERHEAD) || (length > BR_MAX_FRAME_SIZE))
    {
        return BR_RESULT_ERR_SIZE;
    }
    if ((frame[0] != BR_HDR_MAGIC0) || (frame[1] != BR_HDR_MAGIC1))
    {
        return BR_RESULT_ERR_MAGIC;
    }
    if ((frame[3] != BR_TYPE_SKY && frame[2] != BR_HDR_VERSION) ||
        (frame[3] == BR_TYPE_SKY && frame[2] != 0x03U))
    {
        return BR_RESULT_ERR_VERSION;
    }

    payload_len = (uint16_t)(((uint16_t)frame[8] << 8) | (uint16_t)frame[9]);
    if (((uint32_t)payload_len + BR_FRAME_OVERHEAD) != length)
    {
        return BR_RESULT_ERR_LENGTH;
    }

    type = frame[3];
    switch (type)
    {
        case BR_TYPE_LINK_TEST:
            expect_payload = BR_LINK_TEST_PAYLOAD;
            break;
        case BR_TYPE_JOINT_FEEDBACK:
            expect_payload = BR_JOINT_FEEDBACK_PAYLOAD;
            break;
        case BR_TYPE_POSE:
            expect_payload = BR_POSE_PAYLOAD;
            break;
        case BR_TYPE_SKY:
            expect_payload = BR_SKY_PAYLOAD;
            break;
        case BR_TYPE_BLOCK:
            expect_payload = BR_BLOCK_PAYLOAD;
            break;
        default:
            return BR_RESULT_ERR_TYPE;
    }
    if ((uint32_t)payload_len != expect_payload)
    {
        return BR_RESULT_ERR_LENGTH;
    }

    crc_calc = BR_Crc32(frame, length - BR_CRC_SIZE);
    if (crc_calc != BR_ReadU32(&frame[length - BR_CRC_SIZE]))
    {
        return BR_RESULT_ERR_CRC;
    }

    out->type = type;
    out->sequence = BR_ReadU32(&frame[4]);
    out->payload_len = payload_len;
    out->payload = &frame[BR_HDR_SIZE];
    return BR_RESULT_OK;
}

br_result_t BR_Pose_Decode(const uint8_t *frame, uint32_t length, br_pose_frame_t *out)
{
    br_frame_t header;
    br_result_t result;

    result = BR_Frame_Decode(frame, length, &header);
    if (result != BR_RESULT_OK)
    {
        return result;
    }
    if (header.type != BR_TYPE_POSE)
    {
        return BR_RESULT_ERR_TYPE;
    }
    BR_Pose_ParseFields(&header, out);
    return BR_RESULT_OK;
}

/* 把过期时段空出来的桶清掉，窗口才跟着时间往前走。 */
static void BR_RateRoll(uint32_t now_ms)
{
    uint32_t steps = (now_ms - s_rate_start_ms) / BR_RATE_BUCKET_MS;
    uint32_t i;

    if (steps == 0U)
    {
        return;
    }
    if (steps >= BR_RATE_BUCKET_COUNT)
    {
        /* 整窗（>=1s）都过期了：以本时刻作为新窗口起点，一次清空。
         * 不逐桶追，否则刚记进来的那一帧会被下一轮追平过程中清掉，频率瞬间掉 0。 */
        for (i = 0U; i < BR_RATE_BUCKET_COUNT; i++)
        {
            s_rate_bucket[i] = 0U;
        }
        s_rate_index = 0U;
        s_rate_start_ms = now_ms;
        return;
    }
    for (i = 0U; i < steps; i++)
    {
        s_rate_index = (s_rate_index + 1U) % BR_RATE_BUCKET_COUNT;
        s_rate_bucket[s_rate_index] = 0U;
    }
    s_rate_start_ms += steps * BR_RATE_BUCKET_MS;
}

static void BR_RateRefresh(uint32_t now_ms)
{
    uint32_t sum = 0U;
    uint32_t i;

    BR_RateRoll(now_ms);
    for (i = 0U; i < BR_RATE_BUCKET_COUNT; i++)
    {
        sum += s_rate_bucket[i];
    }
    /* 窗口恰好 1s，桶里的帧数相加就是 Hz，再乘 1000 变成 mHz 整数存着，不引入浮点。 */
    g_br_pose.rate_mhz = sum * 1000U;
}

void BR_PoseState_Init(uint32_t now_ms)
{
    uint32_t i;

    g_br_pose.magic = BR_POSE_STATE_MAGIC;
    g_br_pose.layout_version = BR_POSE_LAYOUT_VERSION;
    g_br_pose.valid = 0U;
    g_br_pose.x_mm = 0;
    g_br_pose.y_mm = 0;
    g_br_pose.z_mm = 0;
    g_br_pose.yaw_urad = 0;
    g_br_pose.seq = 0U;
    g_br_pose.pose_time_us = 0U;
    g_br_pose.last_rx_ms = now_ms;
    g_br_pose.uptime_ms = now_ms;
    g_br_pose.accepted = 0U;
    g_br_pose.drop_crc = 0U;
    g_br_pose.drop_order = 0U;
    g_br_pose.drop_format = 0U;
    g_br_pose.rate_mhz = 0U;
    g_br_pose.stale_ms = 0U;
    g_br_pose.link_test_frames = 0U;
    g_br_pose.src_ip = 0U;
    g_br_pose.src_port = 0U;
    g_br_pose.yaw_wrap_count = 0;
    g_br_pose.reserved0 = 0U;
    g_br_pose.reserved1 = 0U;
    g_br_pose.x_m = 0.0f;
    g_br_pose.y_m = 0.0f;
    g_br_pose.z_m = 0.0f;
    g_br_pose.yaw_rad = 0.0f;

    for (i = 0U; i < BR_RATE_BUCKET_COUNT; i++)
    {
        s_rate_bucket[i] = 0U;
    }
    s_rate_index = 0U;
    s_rate_start_ms = now_ms;
    s_have_prev_yaw = 0U;
    Camera_Init();
}

br_result_t BR_PoseState_Receive(uint32_t now_ms, const uint8_t *frame, uint32_t length,
                                 const uint8_t src_ip[4], uint16_t src_port)
{
    br_frame_t header;
    br_pose_frame_t pose;
    br_result_t result;

    g_br_pose.uptime_ms = now_ms;

    result = BR_Frame_Decode(frame, length, &header);
    if (result != BR_RESULT_OK)
    {
        if (result == BR_RESULT_ERR_CRC)
        {
            g_br_pose.drop_crc++;
        }
        else
        {
            g_br_pose.drop_format++;
        }
        return result;
    }

    if (header.type == BR_TYPE_SKY)
    {
        Camera_UpdateSky(now_ms, header.sequence, header.payload, header.payload_len);
        return BR_RESULT_OK;
    }
    if (header.type == BR_TYPE_BLOCK)
    {
        Camera_UpdateBlock(now_ms, header.sequence, header.payload, header.payload_len);
        return BR_RESULT_OK;
    }

    if (header.type == BR_TYPE_LINK_TEST)
    {
        /* 协议规定链路测试不自动回包，只累计条数，用来区分"发出来了"和"网线通但没数据"。 */
        g_br_pose.link_test_frames++;
        return BR_RESULT_OK;
    }
    if (header.type != BR_TYPE_POSE)
    {
        /* 0x02 关节反馈本次不实现发送，收到也不伪造关节数据；96 字节布局里没有它的计数位。 */
        return BR_RESULT_OK;
    }

    BR_Pose_ParseFields(&header, &pose);

    /* 时间戳不严格递增就丢：重复或回放旧包会让车按过去的位姿动，比没有位姿更危险。 */
    if ((g_br_pose.accepted != 0U) && (pose.pose_time_us <= g_br_pose.pose_time_us))
    {
        g_br_pose.drop_order++;
        return BR_RESULT_ERR_ORDER;
    }

    if (s_have_prev_yaw != 0U)
    {
        int32_t delta = (int32_t)(pose.yaw_urad - g_br_pose.yaw_urad);

        if ((delta <= -BR_YAW_WRAP_MIN_URAD) && (delta >= -BR_YAW_WRAP_MAX_URAD))
        {
            g_br_pose.yaw_wrap_count++;
        }
        else if ((delta >= BR_YAW_WRAP_MIN_URAD) && (delta <= BR_YAW_WRAP_MAX_URAD))
        {
            g_br_pose.yaw_wrap_count--;
        }
    }

    g_br_pose.x_mm = pose.x_mm;
    g_br_pose.y_mm = pose.y_mm;
    g_br_pose.z_mm = pose.z_mm;
    g_br_pose.yaw_urad = pose.yaw_urad;
    /* 协议要求解码后换成米和弧度；乘 0.001/1e-6 是精确的十进制换算，不引入额外误差。 */
    g_br_pose.x_m = (float)pose.x_mm * 0.001f;
    g_br_pose.y_m = (float)pose.y_mm * 0.001f;
    g_br_pose.z_m = (float)pose.z_mm * 0.001f;
    g_br_pose.yaw_rad = (float)pose.yaw_urad * 0.000001f;
    g_br_pose.pose_time_us = pose.pose_time_us;
    g_br_pose.seq = pose.sequence;
    g_br_pose.valid = 1U;
    g_br_pose.last_rx_ms = now_ms;
    g_br_pose.stale_ms = 0U;
    g_br_pose.accepted++;
    g_br_pose.src_ip = ((uint32_t)src_ip[0] << 24) | ((uint32_t)src_ip[1] << 16) |
                       ((uint32_t)src_ip[2] << 8) | (uint32_t)src_ip[3];
    g_br_pose.src_port = src_port;
    s_have_prev_yaw = 1U;

    BR_RateRoll(now_ms);
    s_rate_bucket[s_rate_index]++;
    BR_RateRefresh(now_ms);
    return BR_RESULT_OK;
}

void BR_PoseState_Poll(uint32_t now_ms)
{
    g_br_pose.uptime_ms = now_ms;
    Camera_Poll(now_ms);
    BR_RateRefresh(now_ms);

    if (g_br_pose.accepted == 0U)
    {
        g_br_pose.stale_ms = 0U;
        return;
    }

    g_br_pose.stale_ms = now_ms - g_br_pose.last_rx_ms;
    if (g_br_pose.stale_ms > BR_POSE_TIMEOUT_MS)
    {
        if (g_br_pose.valid != 0U)
        {
            g_br_pose.valid = 0U;
            /* 断了这么久，前后两帧的 yaw 已经不是一个连续量，别拿它算圈数。 */
            s_have_prev_yaw = 0U;
        }
        /* x/y/z/yaw 一律留着最后已知值：清零会被上层当成"车回到原点了"。 */
    }
}
