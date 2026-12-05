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

/* W5500 纭欢閰嶇疆 */
#define W5500_CS_LOW()       HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET)
#define W5500_CS_HIGH()      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET)

#define W5500_MAC0           0x02U
#define W5500_MAC1           0x08U
#define W5500_MAC2           0xDCU
#define W5500_MAC3           0x12U
#define W5500_MAC4           0x34U
#define W5500_MAC5           0x56U

#define W5500_UDP_SOCKET     0U
#define W5500_UDP_PORT       5000U

#define W5500_UDP_POLL_MS    2U
#define W5500_UDP_RETRY_MS   100U
#define W5500_UDP_TX_PERIOD_MS 20U
#define BR_PC_PORT            5000U
#define BR_ARM_FEEDBACK_FRAME_SIZE 39U

static uint8_t s_udp_receive_buffer[2048];
static osThreadId_t s_udp_task_handle = NULL;
static osMutexId_t s_udp_socket_mutex = NULL;
static uint32_t s_tx_sequence;
static osSemaphoreId_t s_spi_dma_done;
static volatile uint8_t s_spi_dma_enabled;
static volatile uint8_t s_spi_dma_error;
static uint8_t s_spi_dma_tx[2048] __ALIGNED(32);
static uint8_t s_spi_dma_rx[2048] __ALIGNED(32);

static void W5500_UdpTask(void *argument);
static uint8_t W5500_UdpSocketEnsure(void);
static HAL_StatusTypeDef SPI_DMA_Transfer(const uint8_t *tx, uint8_t *rx, uint16_t len);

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
        if (s_udp_socket_mutex != NULL)
            (void)osMutexAcquire(s_udp_socket_mutex, osWaitForever);
        s_spi_dma_enabled = 1U;
        if (W5500_UdpSocketEnsure() != 0U)
            (void)sendto(W5500_UDP_SOCKET, frame, sizeof(frame), destination_ip, BR_PC_PORT);
        s_spi_dma_enabled = 0U;
        if (s_udp_socket_mutex != NULL)
            (void)osMutexRelease(s_udp_socket_mutex);
    }
}

/* SPI 鐗囬€夋帶锟?*/
static void SPI_CS_Select(void)
{
    W5500_CS_LOW();
}

static void SPI_CS_Deselect(void)
{
    W5500_CS_HIGH();
}

/* W5500 涓寸晫鍖烘帶锟?*/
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

/* SPI 鍗曞瓧鑺傝锟?*/
static HAL_StatusTypeDef SPI_DMA_Transfer(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    uint32_t cache_len = (uint32_t)((len + 31U) & ~31U);
    if (len == 0U || len > sizeof(s_spi_dma_tx)) return HAL_ERROR;
    if (s_spi_dma_enabled == 0U || osKernelGetState() != osKernelRunning)
        return HAL_SPI_TransmitReceive(&hspi6, (uint8_t *)tx, rx, len, 100U);
    if (s_spi_dma_done == NULL) return HAL_ERROR;
    memcpy(s_spi_dma_tx, tx, len);
    SCB_CleanDCache_by_Addr((uint32_t *)s_spi_dma_tx, (int32_t)cache_len);
    SCB_InvalidateDCache_by_Addr((uint32_t *)s_spi_dma_rx, (int32_t)cache_len);
    s_spi_dma_error = 0U;
    (void)osSemaphoreAcquire(s_spi_dma_done, 0U);
    if (HAL_SPI_TransmitReceive_DMA(&hspi6, s_spi_dma_tx, s_spi_dma_rx, len) != HAL_OK) return HAL_ERROR;
    if (osSemaphoreAcquire(s_spi_dma_done, 100U) != osOK) { (void)HAL_SPI_Abort(&hspi6); return HAL_TIMEOUT; }
    if (s_spi_dma_error != 0U) return HAL_ERROR;
    SCB_InvalidateDCache_by_Addr((uint32_t *)s_spi_dma_rx, (int32_t)cache_len);
    if (rx != NULL) memcpy(rx, s_spi_dma_rx, len);
    return HAL_OK;
}

static uint8_t SPI_ReadByte(void)
{
    uint8_t tx = 0xFFU, rx = 0U;
    (void)SPI_DMA_Transfer(&tx, &rx, 1U);
    return rx;
}

static void SPI_WriteByte(uint8_t wb)
{
    uint8_t rx = 0U;
    (void)SPI_DMA_Transfer(&wb, &rx, 1U);
}

static void SPI_BusRead(uint8_t *pBuf, uint16_t len)
{
    memset(s_spi_dma_tx, 0xFF, len);
    if (SPI_DMA_Transfer(s_spi_dma_tx, pBuf, len) != HAL_OK) memset(pBuf, 0, len);
}

static void SPI_BusWrite(uint8_t *pBuf, uint16_t len)
{
    (void)SPI_DMA_Transfer(pBuf, NULL, len);
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == &hspi6 && s_spi_dma_done != NULL) (void)osSemaphoreRelease(s_spi_dma_done);
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == &hspi6 && s_spi_dma_done != NULL)
    {
        s_spi_dma_error = 1U;
        (void)osSemaphoreRelease(s_spi_dma_done);
    }
}

/* W5500 鍒濆锟?*/
void W5500_Port_Init(void)
{
    wiz_NetInfo net_info = {0};

    W5500_CS_HIGH();
    HAL_Delay(50U);

    if (s_wizchip_mutex == NULL)
        s_wizchip_mutex = osMutexNew(NULL);

    /* 娉ㄥ唽 W5500 搴曞眰椹卞姩 */
    reg_wizchip_cris_cbfunc(SPI_CrisEnter, SPI_CrisExit);
    reg_wizchip_cs_cbfunc(SPI_CS_Select, SPI_CS_Deselect);
    reg_wizchip_spi_cbfunc(SPI_ReadByte, SPI_WriteByte);
    reg_wizchip_spiburst_cbfunc(SPI_BusRead, SPI_BusWrite);

    /* 閰嶇疆 Socket 鏀跺彂缂撳啿鍖猴紝姣忎釜 2 KB */
    uint8_t tx_size[8] = {2, 2, 2, 2, 2, 2, 2, 2};
    uint8_t rx_size[8] = {2, 2, 2, 2, 2, 2, 2, 2};

    if (wizchip_init(tx_size, rx_size) != 0)
    {
        return;
    }

    /* 閰嶇疆 MAC 鍦板潃 */
    net_info.mac[0] = W5500_MAC0;
    net_info.mac[1] = W5500_MAC1;
    net_info.mac[2] = W5500_MAC2;
    net_info.mac[3] = W5500_MAC3;
    net_info.mac[4] = W5500_MAC4;
    net_info.mac[5] = W5500_MAC5;

    net_info.ip[0] = 192U;
    net_info.ip[1] = 168U;
    net_info.ip[2] = 7U;
    net_info.ip[3] = 100U;

    /* 閰嶇疆瀛愮綉鎺╃爜 */
    net_info.sn[0] = 255U;
    net_info.sn[1] = 255U;
    net_info.sn[2] = 255U;
    net_info.sn[3] = 0U;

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

/* 鍒涘缓 UDP 閫氫俊浠诲姟 */
void W5500_UdpInit(void)
{
    const osThreadAttr_t udp_task_attributes = {
        .name = "W5500_Udp_Task",
        .stack_size = 2048U,
        .priority = osPriorityNormal
    };


    if (s_udp_socket_mutex == NULL)
        s_udp_socket_mutex = osMutexNew(NULL);
    if (s_spi_dma_done == NULL)
        s_spi_dma_done = osSemaphoreNew(1U, 0U, NULL);

    if (s_udp_task_handle == NULL)
        s_udp_task_handle = osThreadNew(W5500_UdpTask, NULL, &udp_task_attributes);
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

/* UDP receive and transmit task */
static void W5500_UdpTask(void *argument)
{
    (void)argument;

    uint8_t remote_ip[4];
    uint16_t remote_port;
    uint32_t now_ms;
    uint32_t last_tx_ms;

    BR_PoseState_Init(osKernelGetTickCount());
    last_tx_ms = osKernelGetTickCount();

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

        now_ms = osKernelGetTickCount();
        BR_PoseState_Poll(now_ms);
        if ((uint32_t)(now_ms - last_tx_ms) >= W5500_UDP_TX_PERIOD_MS)
        {
            W5500_SendArmFeedback();
            last_tx_ms = now_ms;
        }
        osDelay(W5500_UDP_POLL_MS);
    }
}
