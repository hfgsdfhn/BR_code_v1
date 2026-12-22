#include "main.h"
#include "can.h"
#include "dm_j2325.h"

extern CAN_HandleTypeDef hcan1;

dm_motor_t motor;
float pos;
float val;

static int hal_can_tx(uint32_t std_id, const uint8_t data[8], uint8_t len, void *ctx)
{
    (void)ctx;
    CAN_TxHeaderTypeDef hdr = {0};
    uint32_t mailbox;
    hdr.StdId = std_id;
    hdr.IDE   = CAN_ID_STD;
    hdr.RTR   = CAN_RTR_DATA;
    hdr.DLC   = len;
    return (HAL_CAN_AddTxMessage(&hcan1, &hdr, (uint8_t *)data, &mailbox) == HAL_OK) ? 0 : -1;
}

static void motor_rx_poll(void)
{
    CAN_RxHeaderTypeDef hdr;
    uint8_t data[8];
    while (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0) {
        if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &hdr, data) != HAL_OK) break;
        if (hdr.IDE != CAN_ID_STD) continue;
        dm_parse_feedback(&motor, hdr.StdId, data, (uint8_t)hdr.DLC, HAL_GetTick());
    }
}

void my_motor_init(void)
{
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

    /* DM-S2325-1EC，CAN ID=1, MasterID=0，ctx 传 NULL（回调里没用） */
    dm_init(&motor, 0x01, 0x00, hal_can_tx, NULL);

    /* 切到位置速度模式：写 0x0A=2 并同步 cur_mode */
    dm_switch_mode(&motor, DM_MODE_POS_VEL);

    /* 使能：帧 ID = 0x100+1 = 0x101，数据 ...FC */
    dm_enable(&motor);
}

void my_motor_loop(void)
{
    static uint32_t last_tick = 0;
    uint32_t now = HAL_GetTick();

    motor_rx_poll();               /* 每圈都收，别丢反馈 */

    if (now - last_tick < 10) return;   /* 10ms 周期发控制帧 */
    last_tick = now;

    /* 位置速度模式：到 180°(3.14159rad)，限速 10rad/s */
    dm_pos_vel_control(&motor, pos, 10.0f);
}