#include "bsp_can.h"
#include "cmsis_os2.h"
#include <string.h>

volatile uint32_t can1_cnt;
volatile uint32_t can2_cnt;
volatile uint32_t can1_rx_overflow_count;
volatile uint32_t can2_rx_overflow_count;
volatile uint32_t can1_rx_fifo_overrun_count;
volatile uint32_t can2_rx_fifo_overrun_count;
volatile uint32_t can1_rx_202_count;
volatile uint32_t can1_rx_203_count;
volatile uint32_t can2_rx_202_count;
volatile uint32_t can2_rx_203_count;
volatile uint32_t can2_rx_202_rate_1s;
volatile uint32_t can2_rx_203_rate_1s;
volatile uint32_t can1_tx_count;
volatile uint32_t can2_tx_count;
volatile uint32_t can1_tx_fail_count;
volatile uint32_t can2_tx_fail_count;
volatile uint32_t can1_tx_mailbox_full_count;
volatile uint32_t can2_tx_mailbox_full_count;
volatile uint32_t can2_tx_abort_count;
volatile uint32_t can2_tx_200_count;
volatile uint32_t can2_tx_200_skipped_no_feedback_count;
volatile uint32_t can2_error_count;
volatile uint32_t can2_busoff_count;
volatile uint32_t can2_error_warning_count;
volatile uint32_t can2_error_passive_count;
volatile uint32_t can2_last_error_code;
volatile uint32_t can2_tx_complete_count;
volatile uint32_t can_init_fail_count;
volatile uint32_t can_init_last_error;

static osMessageQueueId_t rx_queue;
static uint32_t can2_rate_last_tick;
static uint32_t can2_rate_last_202;
static uint32_t can2_rate_last_203;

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
    if (h == &hcan2)
    {
        return HAL_CAN_ActivateNotification(h,
            CAN_IT_RX_FIFO1_MSG_PENDING | CAN_IT_RX_FIFO1_OVERRUN |
            CAN_IT_TX_MAILBOX_EMPTY | CAN_IT_ERROR | CAN_IT_ERROR_WARNING |
            CAN_IT_ERROR_PASSIVE | CAN_IT_BUSOFF | CAN_IT_LAST_ERROR_CODE);
    }

    return HAL_CAN_ActivateNotification(h, CAN_IT_RX_FIFO0_MSG_PENDING |
        CAN_IT_RX_FIFO0_OVERRUN);
}

HAL_StatusTypeDef BspCan_Init(void)
{
    HAL_StatusTypeDef can1_status = HAL_OK;
    HAL_StatusTypeDef can2_status = HAL_OK;

    if (!rx_queue)
    {
        can_init_fail_count++;
        can_init_last_error = 1U;
        return HAL_ERROR;
    }

    can1_status = BspCan_Start(&hcan1, 0U, CAN_FILTER_FIFO0);
    if (can1_status != HAL_OK)
    {
        can_init_fail_count++;
        can_init_last_error = 2U;
    }

    can2_status = BspCan_Start(&hcan2, 14U, CAN_FILTER_FIFO1);
    if (can2_status != HAL_OK)
    {
        can_init_fail_count++;
        can_init_last_error = 3U;
    }

    return (can1_status == HAL_OK && can2_status == HAL_OK) ? HAL_OK : HAL_ERROR;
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
        if (f->hcan == &hcan1)
        {
            can1_tx_mailbox_full_count++;
            can1_tx_fail_count++;
        }
        else
        {
            can2_tx_mailbox_full_count++;
            can2_tx_fail_count++;
            /* 0x200 is a cyclic control frame. Discard stale pending
               frames so a temporary missing ACK cannot block the next
               current command permanently. */
            if (f->id_type == CAN_ID_STD && f->id == 0x200U &&
                HAL_CAN_AbortTxRequest(f->hcan,
                    CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2) == HAL_OK)
            {
                can2_tx_abort_count++;
            }
        }
        __set_PRIMASK(mask);
        return false;
    }

    status = HAL_CAN_AddTxMessage(f->hcan, &h, (uint8_t *)f->data, &mb);
    if (status == HAL_OK)
    {
        if (f->hcan == &hcan1)
        {
            can1_tx_count++;
        }
        else
        {
            can2_tx_count++;
            if (f->id_type == CAN_ID_STD && f->id == 0x200U)
                can2_tx_200_count++;
        }
    }
    else if (f->hcan == &hcan1)
    {
        can1_tx_fail_count++;
    }
    else
    {
        can2_tx_fail_count++;
    }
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
            if (f.id_type == CAN_ID_STD && f.id == 0x202U)
                can1_rx_202_count++;
            else if (f.id_type == CAN_ID_STD && f.id == 0x203U)
                can1_rx_203_count++;
        }
        else
        {
            can2_cnt++;
            if (f.id_type == CAN_ID_STD && f.id == 0x202U)
                can2_rx_202_count++;
            else if (f.id_type == CAN_ID_STD && f.id == 0x203U)
                can2_rx_203_count++;
        }

        if (!rx_queue || osMessageQueuePut(rx_queue, &f, 0U, 0U) != osOK)
        {
            if (h == &hcan1)
                can1_rx_overflow_count++;
            else
                can2_rx_overflow_count++;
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

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *h)
{
    if (h == &hcan2)
        can2_tx_complete_count++;
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *h)
{
    if (h == &hcan2)
        can2_tx_complete_count++;
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *h)
{
    if (h == &hcan2)
        can2_tx_complete_count++;
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *h)
{
    if (h == &hcan1)
    {
        if ((h->ErrorCode & HAL_CAN_ERROR_RX_FOV0) != 0U ||
            (h->ErrorCode & HAL_CAN_ERROR_RX_FOV1) != 0U)
            can1_rx_fifo_overrun_count++;
    }
    else if (h == &hcan2)
    {
        can2_error_count++;
        can2_last_error_code = h->ErrorCode;
        if ((h->ErrorCode & HAL_CAN_ERROR_BOF) != 0U)
            can2_busoff_count++;
        if ((h->ErrorCode & HAL_CAN_ERROR_EWG) != 0U)
            can2_error_warning_count++;
        if ((h->ErrorCode & HAL_CAN_ERROR_EPV) != 0U)
            can2_error_passive_count++;
        if ((h->ErrorCode & HAL_CAN_ERROR_RX_FOV0) != 0U ||
            (h->ErrorCode & HAL_CAN_ERROR_RX_FOV1) != 0U)
            can2_rx_fifo_overrun_count++;
    }
}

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

void BspCan_UpdateRates(void)
{
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - can2_rate_last_tick) < 1000U)
        return;

    can2_rx_202_rate_1s = can2_rx_202_count - can2_rate_last_202;
    can2_rx_203_rate_1s = can2_rx_203_count - can2_rate_last_203;
    can2_rate_last_202 = can2_rx_202_count;
    can2_rate_last_203 = can2_rx_203_count;
    can2_rate_last_tick = now;
}
bool BspCan_HasBusOff(void)
{
    return ((hcan1.Instance->ESR | hcan2.Instance->ESR) & CAN_ESR_BOFF) != 0U;
}

bool BspCan_Recover(void)
{
    return !BspCan_HasBusOff();
}
