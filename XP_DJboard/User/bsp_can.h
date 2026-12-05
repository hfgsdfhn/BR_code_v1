#ifndef BSP_CAN_H
#define BSP_CAN_H
#include "can.h"
#include <stdbool.h>
#include <stdint.h>
#define BSP_CAN_RX_QUEUE_DEPTH 64U
#define FDCAN_STANDARD_ID CAN_ID_STD
#define FDCAN_EXTENDED_ID CAN_ID_EXT

typedef struct
{
    CAN_HandleTypeDef *hcan;
    uint32_t id;
    uint32_t id_type;
    uint32_t timestamp_ms;
    uint8_t length;
    uint8_t data[8];
} can_frame_t;

extern volatile uint32_t can1_cnt;
extern volatile uint32_t can2_cnt;
extern volatile uint32_t can1_rx_overflow_count;
extern volatile uint32_t can2_rx_overflow_count;
/* Runtime diagnostics, updated from CAN ISR and transmit path. */
extern volatile uint32_t can1_rx_fifo_overrun_count;
extern volatile uint32_t can2_rx_fifo_overrun_count;
extern volatile uint32_t can1_rx_202_count;
extern volatile uint32_t can1_rx_203_count;
extern volatile uint32_t can2_rx_202_count;
extern volatile uint32_t can2_rx_203_count;
extern volatile uint32_t can2_rx_202_rate_1s;
extern volatile uint32_t can2_rx_203_rate_1s;
extern volatile uint32_t can1_tx_count;
extern volatile uint32_t can2_tx_count;
extern volatile uint32_t can1_tx_fail_count;
extern volatile uint32_t can2_tx_fail_count;
extern volatile uint32_t can1_tx_mailbox_full_count;
extern volatile uint32_t can2_tx_mailbox_full_count;
extern volatile uint32_t can2_tx_abort_count;
extern volatile uint32_t can2_tx_200_count;
extern volatile uint32_t can2_tx_200_skipped_no_feedback_count;
extern volatile uint32_t can2_error_count;
extern volatile uint32_t can2_busoff_count;
extern volatile uint32_t can2_error_warning_count;
extern volatile uint32_t can2_error_passive_count;
extern volatile uint32_t can2_last_error_code;
extern volatile uint32_t can2_tx_complete_count;
extern volatile uint32_t can_init_fail_count;
extern volatile uint32_t can_init_last_error;

bool BspCan_RxQueueInit(void);
HAL_StatusTypeDef BspCan_Init(void);
bool BspCan_Send(const can_frame_t *frame);
bool BspCan_HasBusOff(void);
bool BspCan_Recover(void);
void BspCan_ProcessRx(void);
void BspCan_UpdateRates(void);
void BspCan_OnFrame(const can_frame_t *frame);
#endif
