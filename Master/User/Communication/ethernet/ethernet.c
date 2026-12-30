#include "ethernet.h"
#include "br_protocol.h"
#include "status_task.h"
#include "spi.h"
#include "wizchip_conf.h"
#include "socket.h"
#include "main.h"
#include "cmsis_os2.h"
#include "../../Mechanism/Upper/upper.h"
#include <stdint.h>
#include <string.h>

/* W5500 硬件配置 */
#define W5500_CS_LOW()       HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET)
#define W5500_CS_HIGH()      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET)

#define W5500_MAC0           0x02U
#define W5500_MAC1           0x08U
#define W5500_MAC2           0xDCU
#define W5500_MAC3           0x12U
#define W5500_MAC4           0x34U
#define W5500_MAC5           0x56U

/* 单 socket 单任务，端口 5000 是 BR 侧 MCU_ETHERNET.md 约定的固定端口，不另开 socket。 */
#define W5500_UDP_SOCKET     0U
#define W5500_UDP_PORT       5000U

/* 收包轮询周期 2ms = 500Hz：BR 侧最高 100Hz，超时判定滞后不超过 2ms。 */
#define W5500_UDP_POLL_MS    2U
/* socket 重建失败时歇 100ms 再试，避免 close/socket 在坏网线上打满 CPU。 */
#define W5500_UDP_RETRY_MS   100U
#define W5500_UDP_TX_PERIOD_MS 20U
#define W5500_REMOTE_IP       192U, 168U, 7U, 10U
#define W5500_REMOTE_PORT     5000U
#define W5500_STATUS_PORT     5002U
#define W5500_JOINT_FRAME_SIZE 39U

static uint8_t s_udp_receive_buffer[2048];
static uint32_t s_udp_tx_sequence;

void W5500_UdpTask(void *argument);

static void W5500_WriteU32BE(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value >> 24U);
    dst[1] = (uint8_t)(value >> 16U);
    dst[2] = (uint8_t)(value >> 8U);
    dst[3] = (uint8_t)value;
}

static void W5500_WriteFloat32BE(uint8_t *dst, float value)
{
    uint32_t raw;
    memcpy(&raw, &value, sizeof(raw));
    W5500_WriteU32BE(dst, raw);
}

static void W5500_BuildStatusFrame(uint8_t type, uint8_t arm_index,
                                   uint32_t sequence, uint8_t *frame,
                                   uint16_t *frame_length)
{
    uint16_t payload_length = (type == BR_TYPE_JOINT_FEEDBACK) ? BR_JOINT_FEEDBACK_PAYLOAD : 0U;

    /* 002 载荷末尾四字节虽未定义，但必须明确填零，避免复用栈缓冲区中的旧数据。 */
    memset(frame, 0, W5500_JOINT_FRAME_SIZE);

    frame[0] = BR_HDR_MAGIC0;
    frame[1] = BR_HDR_MAGIC1;
    frame[2] = BR_HDR_VERSION;
    frame[3] = type;
    W5500_WriteU32BE(&frame[4], sequence);
    frame[8] = (uint8_t)(payload_length >> 8U);
    frame[9] = (uint8_t)payload_length;

    if (type == BR_TYPE_JOINT_FEEDBACK)
    {
        frame[10] = arm_index;
        for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; joint++)
        {
            W5500_WriteFloat32BE(&frame[11U + joint * 4U],
                                 arm_feedback_angle[arm_index][joint]);
        }
    }

    W5500_WriteU32BE(&frame[10U + payload_length],
                     BR_Crc32(frame, 10U + payload_length));
    *frame_length = (uint16_t)(BR_FRAME_OVERHEAD + payload_length);
}

/* 按协议偏移写入，避免结构体对齐和枚举宽度影响上位机解析。 */
static void W5500_BuildCommonFrame(const status_common_t *s, uint32_t sequence, uint8_t *frame)
{
    frame[0] = BR_HDR_MAGIC0;
    frame[1] = BR_HDR_MAGIC1;
    frame[2] = BR_HDR_VERSION;
    frame[3] = BR_TYPE_STATUS_COMMON;
    W5500_WriteU32BE(&frame[4], sequence);
    frame[8] = 0U;
    frame[9] = BR_STATUS_COMMON_PAYLOAD;

    W5500_WriteFloat32BE(&frame[10], s->dt35_right);
    W5500_WriteFloat32BE(&frame[14], s->dt35_front);
    frame[18] = (uint8_t)((uint16_t)s->remote.joy_x >> 8U);
    frame[19] = (uint8_t)s->remote.joy_x;
    frame[20] = (uint8_t)((uint16_t)s->remote.joy_y >> 8U);
    frame[21] = (uint8_t)s->remote.joy_y;
    frame[22] = s->remote.shoulder_left;
    frame[23] = s->remote.shoulder_right;
    frame[24] = s->remote.switch_state;
    memcpy(&frame[25], s->remote.key, 3U);
    W5500_WriteU32BE(&frame[28], s->remote.last_update_tick);
    frame[32] = s->remote.online;
    W5500_WriteFloat32BE(&frame[33], s->chassis_ctrl.target_speed.vx);
    W5500_WriteFloat32BE(&frame[37], s->chassis_ctrl.target_speed.vy);
    W5500_WriteFloat32BE(&frame[41], s->chassis_ctrl.target_speed.vw);
    W5500_WriteFloat32BE(&frame[45], s->chassis_ctrl.current_speed.vx);
    W5500_WriteFloat32BE(&frame[49], s->chassis_ctrl.current_speed.vy);
    W5500_WriteFloat32BE(&frame[53], s->chassis_ctrl.current_speed.vw);
    W5500_WriteFloat32BE(&frame[57], s->chassis_ctrl.pos.x);
    W5500_WriteFloat32BE(&frame[61], s->chassis_ctrl.pos.y);
    W5500_WriteFloat32BE(&frame[65], s->chassis_ctrl.pos.z);
    frame[69] = (uint8_t)s->path_status.path_flag;
    frame[70] = (uint8_t)s->path_status.is_path_finish;
    W5500_WriteFloat32BE(&frame[71], s->path_status.target_yaw);
    W5500_WriteFloat32BE(&frame[75], s->chassis_ctrl.target_yaw);
    W5500_WriteFloat32BE(&frame[79], s->chassis_ctrl.current_yaw);
    W5500_WriteFloat32BE(&frame[83], s->stp23l_up_distance_cm);
    W5500_WriteFloat32BE(&frame[87], s->stp23l_down_distance_cm);
    W5500_WriteU32BE(&frame[91], s->sequence);
    frame[95] = s->upper_load;
    W5500_WriteU32BE(&frame[96], BR_Crc32(frame, 96U));
}

static void W5500_SendStatusFrames(void)
{
    static uint8_t destination_ip[4] = {W5500_REMOTE_IP};
    static uint32_t status_tx_sequence;
    status_common_t snapshot;
    uint8_t frame[BR_STATUS_COMMON_FRAME_SIZE];
    uint16_t frame_length;

    W5500_BuildStatusFrame(BR_TYPE_LINK_TEST, 0U, ++s_udp_tx_sequence,
                           frame, &frame_length);
    sendto(W5500_UDP_SOCKET, frame, frame_length, destination_ip, W5500_REMOTE_PORT);

    W5500_BuildStatusFrame(BR_TYPE_JOINT_FEEDBACK, ARM_LARM_INDEX,
                           ++s_udp_tx_sequence, frame, &frame_length);
    sendto(W5500_UDP_SOCKET, frame, frame_length, destination_ip, W5500_REMOTE_PORT);

    W5500_BuildStatusFrame(BR_TYPE_JOINT_FEEDBACK, ARM_RARM_INDEX,
                           ++s_udp_tx_sequence, frame, &frame_length);
    sendto(W5500_UDP_SOCKET, frame, frame_length, destination_ip, W5500_REMOTE_PORT);

    if (Status_GetSnapshot(&snapshot))
    {
        W5500_BuildCommonFrame(&snapshot, ++status_tx_sequence, frame);
        sendto(W5500_UDP_SOCKET, frame, BR_STATUS_COMMON_FRAME_SIZE, destination_ip, W5500_STATUS_PORT);
    }
}

/* SPI 片选控制 */
static void SPI_CS_Select(void)
{
    W5500_CS_LOW();
}

static void SPI_CS_Deselect(void)
{
    W5500_CS_HIGH();
}

/* W5500 临界区控制 */
static uint32_t s_wizchip_primask;
static uint32_t s_wizchip_critical_depth;

static void SPI_CrisEnter(void)
{
    if (s_wizchip_critical_depth == 0U)
    {
        s_wizchip_primask = __get_PRIMASK();
    }

    __disable_irq();
    s_wizchip_critical_depth++;
}

static void SPI_CrisExit(void)
{
    if (s_wizchip_critical_depth == 0U)
    {
        return;
    }

    s_wizchip_critical_depth--;

    if (s_wizchip_critical_depth == 0U)
    {
        if (s_wizchip_primask == 0U)
        {
            __enable_irq();
        }
    }
}

/* SPI 单字节读取 */
static uint8_t SPI_ReadByte(void)
{
    uint8_t rx_data = 0U;
    uint8_t tx_data = 0xFFU;

    if (HAL_SPI_TransmitReceive(&hspi6, &tx_data, &rx_data, 1U, 1U) != HAL_OK)
    {
        return 0U;
    }

    return rx_data;
}

/* SPI 单字节写入 */
static void SPI_WriteByte(uint8_t wb)
{
    uint8_t rx_data = 0U;

    (void)HAL_SPI_TransmitReceive(&hspi6, &wb, &rx_data, 1U, 1U);
}

/* SPI 批量读取 */
static void SPI_BusRead(uint8_t *pBuf, uint16_t len)
{
    uint8_t tx_data = 0xFFU;

    for (uint16_t i = 0U; i < len; i++)
    {
        if (HAL_SPI_TransmitReceive(&hspi6, &tx_data, &pBuf[i], 1U, 1U) != HAL_OK)
        {
            pBuf[i] = 0U;
        }
    }
}

/* SPI 批量写入 */
static void SPI_BusWrite(uint8_t *pBuf, uint16_t len)
{
    uint8_t rx_data[32];

    while (len > 0U)
    {
        uint16_t chunk = (len > sizeof(rx_data)) ? (uint16_t)sizeof(rx_data) : len;

        if (HAL_SPI_TransmitReceive(&hspi6, pBuf, rx_data, chunk, 1U) != HAL_OK)
        {
            return;
        }

        pBuf += chunk;
        len = (uint16_t)(len - chunk);
    }
}

/* W5500 初始化 */
void W5500_Port_Init(void)
{
    wiz_NetInfo net_info = {0};

    W5500_CS_HIGH();
    HAL_Delay(50U);

    /* 注册 W5500 底层驱动 */
    reg_wizchip_cris_cbfunc(SPI_CrisEnter, SPI_CrisExit);
    reg_wizchip_cs_cbfunc(SPI_CS_Select, SPI_CS_Deselect);
    reg_wizchip_spi_cbfunc(SPI_ReadByte, SPI_WriteByte);
    reg_wizchip_spiburst_cbfunc(SPI_BusRead, SPI_BusWrite);

    /* 配置 Socket 收发缓冲区，每个 2 KB */
    uint8_t tx_size[8] = {2, 2, 2, 2, 2, 2, 2, 2};
    uint8_t rx_size[8] = {2, 2, 2, 2, 2, 2, 2, 2};

    if (wizchip_init(tx_size, rx_size) != 0)
    {
        return;
    }

    /* 配置 MAC 地址 */
    net_info.mac[0] = W5500_MAC0;
    net_info.mac[1] = W5500_MAC1;
    net_info.mac[2] = W5500_MAC2;
    net_info.mac[3] = W5500_MAC3;
    net_info.mac[4] = W5500_MAC4;
    net_info.mac[5] = W5500_MAC5;

    /* 静态 IP 换成 192.168.7.100/24：BR 的 eno1 已经用 192.168.1.0/24 接 MID-360
     * （BR 192.168.1.50、雷达 192.168.1.175），旧的 192.168.1.100 与雷达同网段冲突。
     * BR 侧对接网口 enp4s0 配 192.168.7.10/24，本板卡是这个网段里的 .100。 */
    net_info.ip[0] = 192U;
    net_info.ip[1] = 168U;
    net_info.ip[2] = 7U;
    net_info.ip[3] = 100U;

    /* 配置子网掩码 */
    net_info.sn[0] = 255U;
    net_info.sn[1] = 255U;
    net_info.sn[2] = 255U;
    net_info.sn[3] = 0U;

    /* 网关和 DNS 都填 0.0.0.0：本板只做同网段点对点，不路由、不解析域名；
     * 填一个不存在的网关会让 W5500 把跨网段包发进空口。 */
    net_info.gw[0] = 0U;
    net_info.gw[1] = 0U;
    net_info.gw[2] = 0U;
    net_info.gw[3] = 0U;

    net_info.dns[0] = 0U;
    net_info.dns[1] = 0U;
    net_info.dns[2] = 0U;
    net_info.dns[3] = 0U;

    net_info.dhcp = NETINFO_STATIC;

    wizchip_setnetinfo(&net_info);

}

/* 创建 UDP 通信任务 */
static uint8_t W5500_UdpSocketEnsure(void)
{
    uint8_t socket_status = getSn_SR(W5500_UDP_SOCKET);

    if (socket_status == SOCK_UDP)
    {
        return 1U;
    }
    if (socket_status != SOCK_CLOSED)
    {
        (void)close(W5500_UDP_SOCKET);
        return 0U;
    }
    if (socket(W5500_UDP_SOCKET, Sn_MR_UDP, W5500_UDP_PORT, SF_IO_NONBLOCK) < 0)
    {
        return 0U;
    }
    return 1U;
}

/* UDP 收包任务：只收不发。协议要求 0x01 链路测试不自动回包，
 * 所以整条发送路径（A5 5A 状态帧、tx 队列、s_status_rx）随旧应用层帧一起删掉，不留兼容分支。 */
void W5500_UdpTask(void *argument)
{
    (void)argument;

    uint8_t remote_ip[4];
    uint16_t remote_port;
    uint32_t now_ms;
    uint32_t last_tx_ms = 0U;

    BR_PoseState_Init(osKernelGetTickCount());

    for (;;)
    {
        if (W5500_UdpSocketEnsure() != 0U)
        {
            int32_t received;

            now_ms = osKernelGetTickCount();
            received = recvfrom(
                W5500_UDP_SOCKET,
                s_udp_receive_buffer,
                sizeof(s_udp_receive_buffer),
                remote_ip,
                &remote_port
            );

            /* recvfrom 非阻塞：SOCK_BUSY(<0) 就是这一轮没包，>0 才是真实数据报。
             * 收到的每一包都过一遍解码，合法 0x03 更新位姿，其余按类别计数丢弃。 */
            if (received > 0)
            {
                (void)BR_PoseState_Receive(now_ms, s_udp_receive_buffer, (uint32_t)received,
                                           remote_ip, remote_port);
            }
        }
        else
        {
            osDelay(W5500_UDP_RETRY_MS);
        }

        /* 超时与频率统计不能挂在收包上：BR 停发时就靠这里把 valid 拉回 0。 */
        BR_PoseState_Poll(osKernelGetTickCount());
        now_ms = osKernelGetTickCount();
        /* 发送限速为 20ms，避免占用接收轮询和高频中断调度。 */
        if ((W5500_UdpSocketEnsure() != 0U) &&
            ((uint32_t)(now_ms - last_tx_ms) >= W5500_UDP_TX_PERIOD_MS))
        {
            W5500_SendStatusFrames();
            last_tx_ms = now_ms;
        }
        osDelay(W5500_UDP_POLL_MS);
    }
}
