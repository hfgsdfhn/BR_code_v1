#include "bsp_can.h"
#include "cmsis_os2.h"
#include <string.h>
volatile uint32_t can1_cnt;
volatile uint32_t can2_cnt;
volatile uint32_t can1_rx_overflow_count;
volatile uint32_t can2_rx_overflow_count;
static osMessageQueueId_t rx_queue;

bool BspCan_RxQueueInit(void)
{
    if (!rx_queue)
    {
        rx_queue = osMessageQueueNew(BSP_CAN_RX_QUEUE_DEPTH, sizeof(can_frame_t), NULL);
    }
    return rx_queue != NULL;
}

static HAL_StatusTypeDef BspCan_Start(CAN_HandleTypeDef *h, uint32_t bank, uint32_t fifo)
{
    CAN_FilterTypeDef f = {0};
    f.FilterBank = bank;
    f.FilterMode = CAN_FILTERMODE_IDMASK;
    f.FilterScale = CAN_FILTERSCALE_32BIT;
    f.FilterFIFOAssignment = fifo;
    f.FilterActivation = ENABLE;
    f.SlaveStartFilterBank = 14U;
    if (HAL_CAN_ConfigFilter(h, &f) != HAL_OK || HAL_CAN_Start(h) != HAL_OK)
    {
        return HAL_ERROR;
    }
    return HAL_CAN_ActivateNotification(h, fifo == CAN_FILTER_FIFO0 ? CAN_IT_RX_FIFO0_MSG_PENDING
                                                                    : CAN_IT_RX_FIFO1_MSG_PENDING);
}

HAL_StatusTypeDef BspCan_Init(void)
{
    if (!rx_queue || BspCan_Start(&hcan1, 0U, CAN_FILTER_FIFO0) != HAL_OK ||
        BspCan_Start(&hcan2, 14U, CAN_FILTER_FIFO1) != HAL_OK)
        return HAL_ERROR;
    return HAL_OK;
}

bool BspCan_Send(const can_frame_t *f)
{
    CAN_TxHeaderTypeDef h = {0};
    uint32_t mb;
    uint32_t mask;
    HAL_StatusTypeDef status;
    if (!f || f->length > 8U || (f->hcan != &hcan1 && f->hcan != &hcan2) ||
        (f->id_type != CAN_ID_STD && f->id_type != CAN_ID_EXT) ||
        f->id > (f->id_type == CAN_ID_STD ? 0x7FFU : 0x1FFFFFFFU))
    {
        return false;
    }
    h.IDE = f->id_type;
    h.StdId = f->id;
    h.ExtId = f->id;
    h.RTR = CAN_RTR_DATA;
    h.DLC = f->length;
    mask = __get_PRIMASK();
    __disable_irq();
    if (!HAL_CAN_GetTxMailboxesFreeLevel(f->hcan))
    {
        __set_PRIMASK(mask);
        return false;
    }
    status = HAL_CAN_AddTxMessage(f->hcan, &h, (uint8_t *)f->data, &mb);
    __set_PRIMASK(mask);
    return status == HAL_OK;
}

static void BspCan_Receive(CAN_HandleTypeDef *h, uint32_t fifo)
{
    CAN_RxHeaderTypeDef r;
    can_frame_t f;
    while (HAL_CAN_GetRxFifoFillLevel(h, fifo))
    {
        memset(&f, 0, sizeof(f));
        if (HAL_CAN_GetRxMessage(h, fifo, &r, f.data) != HAL_OK)
        {
            return;
        }
        if (r.RTR != CAN_RTR_DATA || r.DLC > 8U)
        {
            continue;
        }
        f.hcan = h;
        f.id_type = r.IDE;
        f.id = r.IDE == CAN_ID_STD ? r.StdId : r.ExtId;
        f.length = (uint8_t)r.DLC;
        f.timestamp_ms = HAL_GetTick();
        if (h == &hcan1)
        {
            can1_cnt++;
        }
        else
        {
            can2_cnt++;
        }
        if (!rx_queue || osMessageQueuePut(rx_queue, &f, 0U, 0U) != osOK)
        {
            if (h == &hcan1)
            {
                can1_rx_overflow_count++;
            }
            else
            {
                can2_rx_overflow_count++;
            }
        }
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *h)
{
    BspCan_Receive(h, CAN_RX_FIFO0);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *h)
{
    BspCan_Receive(h, CAN_RX_FIFO1);
}

/* Cup task processes all pending frames before servicing targets. */
void BspCan_ProcessRx(void)
{
    can_frame_t frame;
    uint32_t count = 0U;
    while (count < BSP_CAN_RX_QUEUE_DEPTH && osMessageQueueGet(rx_queue, &frame, NULL, 0U) == osOK)
    {
        BspCan_OnFrame(&frame);
        count++;
    }
}

bool BspCan_HasBusOff(void)
{
    return ((hcan1.Instance->ESR | hcan2.Instance->ESR) & CAN_ESR_BOFF) != 0U;
}

bool BspCan_Recover(void)
{
    /* ABOM is enabled in CubeMX. Avoid resetting both peripherals or replaying old targets. */
    return !BspCan_HasBusOff();
}
