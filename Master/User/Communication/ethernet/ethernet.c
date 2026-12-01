#include "ethernet.h"
#include "br_protocol.h"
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

/* �?socket 单任务，端口 5000 �?BR �?MCU_ETHERNET.md 约定的固定端口，不另开 socket�?*/
#define W5500_UDP_SOCKET     0U
#define W5500_UDP_PORT       5000U

/* 收包轮询周期 2ms = 500Hz：BR 侧最�?100Hz，超时判定滞后不超过 2ms�?*/
#define W5500_UDP_POLL_MS    2U
/* socket 重建失败时歇 100ms 再试，避�?close/socket 在坏网线上打�?CPU�?*/
#define W5500_UDP_RETRY_MS   100U
#define W5500_UDP_TX_PERIOD_MS 20U
#define BR_PC_PORT            5000U
#define BR_ARM_FEEDBACK_FRAME_SIZE 39U

static uint8_t s_udp_receive_buffer[2048];
static osThreadId_t s_udp_task_handle = NULL;
static osThreadId_t s_udp_tx_task_handle = NULL;
static osMutexId_t s_udp_socket_mutex = NULL;
static uint32_t s_tx_sequence;

static void W5500_UdpTask(void *argument);
static void W5500_UdpTxTask(void *argument);

static void BR_WriteU32(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)(value >> 24U);
    p[1] = (uint8_t)(value >> 16U);
    p[2] = (uint8_t)(value >> 8U);
    p[3] = (uint8_t)value;
}

static void BR_WriteFloat32(uint8_t *p, float value)
{
    uint8_t raw[4];
    memcpy(raw, &value, sizeof(raw));
    p[0] = raw[3];
    p[1] = raw[2];
    p[2] = raw[1];
    p[3] = raw[0];
}

static void BR_BuildArmFeedbackFrame(uint8_t arm_type, uint32_t sequence,
                                     uint8_t frame[BR_ARM_FEEDBACK_FRAME_SIZE])
{
    frame[0] = BR_HDR_MAGIC0;
    frame[1] = BR_HDR_MAGIC1;
    frame[2] = BR_HDR_VERSION;
    frame[3] = BR_TYPE_JOINT_FEEDBACK;
    BR_WriteU32(&frame[4], sequence);
    frame[8] = 0U;
    frame[9] = 25U;
    frame[10] = arm_type;

    for (uint8_t joint = 0U; joint < ARM_JOINT_COUNT; joint++)
        BR_WriteFloat32(&frame[11U + joint * 4U], arm_feedback_angle[arm_type][joint]);

    BR_WriteU32(&frame[35], BR_Crc32(frame, 35U));
}

static void W5500_SendArmFeedback(void)
{
    uint8_t destination_ip[4] = {192U, 168U, 7U, 10U};
    uint8_t frame[BR_ARM_FEEDBACK_FRAME_SIZE];

    for (uint8_t arm_type = ARM_LARM_INDEX; arm_type <= ARM_RARM_INDEX; arm_type++)
    {
        BR_BuildArmFeedbackFrame(arm_type, ++s_tx_sequence, frame);
        (void)sendto(W5500_UDP_SOCKET, frame, sizeof(frame), destination_ip, BR_PC_PORT);
    }
}

/* SPI 片选控�?*/
static void SPI_CS_Select(void)
{
    W5500_CS_LOW();
}

static void SPI_CS_Deselect(void)
{
    W5500_CS_HIGH();
}

/* W5500 临界区控�?*/
static osMutexId_t s_wizchip_mutex;
static uint32_t s_wizchip_critical_depth;

static void SPI_CrisEnter(void)
{
    if (s_wizchip_critical_depth == 0U && s_wizchip_mutex != NULL && osKernelGetState() == osKernelRunning)
        (void)osMutexAcquire(s_wizchip_mutex, osWaitForever);
    s_wizchip_critical_depth++;
}

static void SPI_CrisExit(void)
{
    if (s_wizchip_critical_depth == 0U) return;
    s_wizchip_critical_depth--;
    if (s_wizchip_critical_depth == 0U && s_wizchip_mutex != NULL && osKernelGetState() == osKernelRunning)
        (void)osMutexRelease(s_wizchip_mutex);
}

/* SPI 单字节读�?*/
static uint8_t SPI_ReadByte(void)
{
    uint8_t rx_data = 0U;
    uint8_t tx_data = 0xFFU;

    if (HAL_SPI_TransmitReceive(&hspi6, &tx_data, &rx_data, 1U, 100U) != HAL_OK)
    {
        return 0U;
    }

    return rx_data;
}

/* SPI 单字节写�?*/
static void SPI_WriteByte(uint8_t wb)
{
    uint8_t rx_data = 0U;

    (void)HAL_SPI_TransmitReceive(&hspi6, &wb, &rx_data, 1U, 100U);
}

/* SPI 批量读取 */
static void SPI_BusRead(uint8_t *pBuf, uint16_t len)
{
    uint8_t tx_data = 0xFFU;

    for (uint16_t i = 0U; i < len; i++)
    {
        if (HAL_SPI_TransmitReceive(&hspi6, &tx_data, &pBuf[i], 1U, 100U) != HAL_OK)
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

        if (HAL_SPI_TransmitReceive(&hspi6, pBuf, rx_data, chunk, 100U) != HAL_OK)
        {
            return;
        }

        pBuf += chunk;
        len = (uint16_t)(len - chunk);
    }
}

/* W5500 初始�?*/
void W5500_Port_Init(void)
{
    wiz_NetInfo net_info = {0};

    W5500_CS_HIGH();
    HAL_Delay(50U);

    if (s_wizchip_mutex == NULL)
        s_wizchip_mutex = osMutexNew(NULL);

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

    /* 静�?IP 换成 192.168.7.100/24：BR �?eno1 已经�?192.168.1.0/24 �?MID-360
     * （BR 192.168.1.50、雷�?192.168.1.175），旧的 192.168.1.100 与雷达同网段冲突�?
     * BR 侧对接网�?enp4s0 �?192.168.7.10/24，本板卡是这个网段里�?.100�?*/
    net_info.ip[0] = 192U;
    net_info.ip[1] = 168U;
    net_info.ip[2] = 7U;
    net_info.ip[3] = 100U;

    /* 配置子网掩码 */
    net_info.sn[0] = 255U;
    net_info.sn[1] = 255U;
    net_info.sn[2] = 255U;
    net_info.sn[3] = 0U;

    /* 网关�?DNS 都填 0.0.0.0：本板只做同网段点对点，不路由、不解析域名�?
     * 填一个不存在的网关会�?W5500 把跨网段包发进空口�?*/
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
void W5500_UdpInit(void)
{
    const osThreadAttr_t udp_task_attributes = {
        .name = "W5500_Udp_Rx_Task",
        .stack_size = 2048U,
        .priority = osPriorityNormal
    };
    const osThreadAttr_t udp_tx_task_attributes = {
        .name = "W5500_Udp_Tx_Task",
        .stack_size = 2048U,
        .priority = osPriorityBelowNormal
    };

    if (s_udp_socket_mutex == NULL)
        s_udp_socket_mutex = osMutexNew(NULL);

    if (s_udp_task_handle == NULL)
        s_udp_task_handle = osThreadNew(W5500_UdpTask, NULL, &udp_task_attributes);
    if (s_udp_tx_task_handle == NULL)
        s_udp_tx_task_handle = osThreadNew(W5500_UdpTxTask, NULL, &udp_tx_task_attributes);
}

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

/* UDP receive task */
static void W5500_UdpTask(void *argument)
{
    (void)argument;
    uint8_t remote_ip[4];
    uint16_t remote_port;
    uint32_t now_ms;
    BR_PoseState_Init(osKernelGetTickCount());
    for (;;)
    {
        if (s_udp_socket_mutex != NULL)
            (void)osMutexAcquire(s_udp_socket_mutex, osWaitForever);
        if (W5500_UdpSocketEnsure() != 0U)
        {
            int32_t received = recvfrom(W5500_UDP_SOCKET, s_udp_receive_buffer,
                                        sizeof(s_udp_receive_buffer), remote_ip, &remote_port);
            now_ms = osKernelGetTickCount();
            if (received > 0)
                (void)BR_PoseState_Receive(now_ms, s_udp_receive_buffer, (uint32_t)received,
                                           remote_ip, remote_port);
        }
        if (s_udp_socket_mutex != NULL)
            (void)osMutexRelease(s_udp_socket_mutex);
        BR_PoseState_Poll(osKernelGetTickCount());
        osDelay(W5500_UDP_POLL_MS);
    }
}

/* UDP transmit task */
static void W5500_UdpTxTask(void *argument)
{
    (void)argument;
    for (;;)
    {
        if (s_udp_socket_mutex != NULL)
            (void)osMutexAcquire(s_udp_socket_mutex, osWaitForever);
        if (W5500_UdpSocketEnsure() != 0U)
            W5500_SendArmFeedback();
        if (s_udp_socket_mutex != NULL)
            (void)osMutexRelease(s_udp_socket_mutex);
        osDelay(W5500_UDP_TX_PERIOD_MS);
    }
}
