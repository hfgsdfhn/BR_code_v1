
#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdbool.h>
#include <stdint.h>
#include "fdcan.h"

#define BSP_CAN_RX_QUEUE_DEPTH 512U
#define BSP_CAN_RX_MAX_FRAMES_PER_SLICE 64U

#define BSP_CAN_RECOVER_INTERVAL_MS 10U
#define BSP_CAN_CHANNEL_COUNT 3U
#define BSP_CAN_ERROR_RECOVER_TEC 200U
#define BSP_CAN_ERROR_RECOVER_REC 120U

extern volatile uint32_t can1_cnt;
extern volatile uint32_t can2_cnt;
extern volatile uint32_t can3_cnt;
extern volatile uint32_t can1_tx_cnt;
extern volatile uint32_t can2_tx_cnt;
extern volatile uint32_t can3_tx_cnt;
extern volatile uint32_t can1_rx_overflow_count;
extern volatile uint32_t can2_rx_overflow_count;
extern volatile uint32_t can3_rx_overflow_count;

typedef struct
{
    uint32_t tx_enqueued;
    uint32_t tx_fifo_full;
    uint32_t tx_hal_error;
    uint32_t last_tx_hal_error;
    uint32_t bus_off_count;
    uint32_t rx_standard;
    uint32_t rx_extended;
    uint32_t rx_hw_lost_events;
    uint32_t rx_invalid;
    uint32_t last_rx_id;

    uint32_t recover_success;
    uint32_t recover_attempts;
    uint32_t recover_failed;
    uint32_t recover_last_tick;
} bsp_can_diagnostics_t;
extern volatile bsp_can_diagnostics_t can1_diag, can2_diag, can3_diag;

typedef struct
{
    FDCAN_HandleTypeDef *hfdcan;
    uint32_t id;
    uint32_t id_type;
    uint8_t length;
    /* 帧进入软件队列的时刻（DWT 周期计数），在中断里打戳；用它算相邻帧间隔，
       不能用任务里取帧的时刻，否则任务被挤占后一串帧的时间戳全挤在一起。 */
    uint32_t rx_cycle;
    uint8_t data[8];
} can_frame_t;

HAL_StatusTypeDef BspCan_Init(void);

bool BspCan_RxQueueInit(void);

void BspCan_RxTask(void *argument);

void BspCan_OnFrame(const can_frame_t *frame);

bool BspCan_Send(const can_frame_t *frame);

bool BspCan_HasBusOff(void);

bool BspCan_Recover(void);

void BspCan_Service(void);

#endif
