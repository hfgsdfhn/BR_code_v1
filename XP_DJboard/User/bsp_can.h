#ifndef BSP_CAN_H
#define BSP_CAN_H
#include "can.h"
#include <stdbool.h>
#include <stdint.h>
#define BSP_CAN_RX_QUEUE_DEPTH 64U
/* Driver compatibility names; values are bxCAN IDE values, not FDCAN HAL values. */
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
bool BspCan_RxQueueInit(void);
HAL_StatusTypeDef BspCan_Init(void);
bool BspCan_Send(const can_frame_t *frame);
bool BspCan_HasBusOff(void);
bool BspCan_Recover(void);
void BspCan_ProcessRx(void);
void BspCan_OnFrame(const can_frame_t *frame);
#endif
