/*
 * 机械臂轨迹上位机 —— MCU 侧发送端示例
 * ---------------------------------------------------------------------------
 * 目标：把 arm_feedback_angle[2][5]（单位 deg）以 100~200 Hz 从 USART10(huart10)
 *       发给电脑侧无线 DAPLink，上位机解析后绘图并记录轨迹。
 *
 * 协议（与上位机 Protocol.cs 对应）：
 *   AA 55 | 0x01 | 0x01 | seq(u16 LE) | len(u8) | payload | crc16(u16 LE)
 *   payload = mask(1B) + 每臂 5 × int16 LE（0.01 度）
 *   mask bit0=左臂 bit1=右臂；两臂全发 len = 21，整帧 30 字节
 *   CRC-16/CCITT-FALSE：初值 0xFFFF，多项式 0x1021，校验 [版本..payload]
 *
 * 说明：本文件的等价实现已内置到固件 User/Task/arm_task.c 的 Arm_LinkTxService()，
 *      由 Arm_Task（2 ms 周期）每 5 ms 调用一次，用 HAL_UART_Transmit_IT 异步发出，
 *      不需要再新增任务或文件；下面保留完整实现，供移植/对照使用。
 *
 * 移植说明：
 *   - 波特率必须与上位机一致，且与 huart10 初始化一致（当前工程 921600 8N1，PE2=RX/PE3=TX）。
 *   - 本示例用 HAL_UART_Transmit 直接阻塞发送（30 字节 @921600 约 0.33 ms）。
 *     若工程里已有 bsp_uart 发送队列，可把 BR_SendJointFrame 末尾的发送换成
 *     对应的入队函数，避免阻塞任务；队列深度不小于 2 即可。
 *   - 频率越高上位机曲线越顺：200 Hz × 30 B ≈ 6 KB/s，921600 余量充足（无线链路需同样支持）。
 *   - 关节顺序必须与固件一致：根部 / 肩部 / 肘部 / 腕部 / 旋转。
 * ---------------------------------------------------------------------------
 */

#include <stdint.h>
#include <string.h>

/* 按实际工程替换为对应头文件 */
#include "main.h"
#include "usart.h"          /* huart10 */
#include "upper.h"          /* arm_feedback_angle[2][5]、ARM_JOINT_* 枚举 */

#define BR_VERSION          0x01u
#define BR_TYPE_JOINTS      0x01u
#define BR_JOINT_COUNT      5u
#define BR_ARM_COUNT        2u
/* 两臂都发：payload 21 B，整帧 30 B；留余量到 32 */
#define BR_MAX_FRAME        32u
#define BR_PAYLOAD_LEN      (1u + BR_ARM_COUNT * BR_JOINT_COUNT * 2u)
#define BR_FRAME_LEN        (7u + BR_PAYLOAD_LEN + 2u)

static uint16_t s_seq;

/* CRC-16/CCITT-FALSE：init 0xFFFF，poly 0x1021 */
static uint16_t BR_Crc16(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFu;
    for (uint32_t i = 0; i < len; i++)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0; bit < 8u; bit++)
        {
            if (crc & 0x8000u)
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            else
                crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* 角度(deg) -> 0.01 度，限幅到 int16 */
static int16_t BR_ToCentiDeg(float deg)
{
    float value = deg * 100.0f;
    if (value > 32767.0f)  value = 32767.0f;
    if (value < -32768.0f) value = -32768.0f;
    return (int16_t)(value >= 0.0f ? (value + 0.5f) : (value - 0.5f));
}

/*
 * 发送一帧关节角度。
 * mask: bit0 = 左臂有效，bit1 = 右臂有效
 * 返回：0 成功，-1 参数/发送错误
 */
int BR_SendJointFrame(uint8_t mask, const float left[BR_JOINT_COUNT], const float right[BR_JOINT_COUNT])
{
    uint8_t frame[BR_MAX_FRAME];
    uint32_t index = 0;
    uint32_t len;

    if ((mask & 0x03u) == 0u) return -1;

    frame[index++] = 0xAAu;                 /* 帧头 */
    frame[index++] = 0x55u;
    frame[index++] = BR_VERSION;            /* 版本 */
    frame[index++] = BR_TYPE_JOINTS;        /* 类型 */
    frame[index++] = (uint8_t)(s_seq & 0xFFu);
    frame[index++] = (uint8_t)((s_seq >> 8) & 0xFFu);

    len = 1u + ((mask & 0x01u) ? 10u : 0u) + ((mask & 0x02u) ? 10u : 0u);
    frame[index++] = (uint8_t)len;          /* payload 长度 */

    frame[index++] = mask;                  /* 载荷：臂掩码 */

    if (mask & 0x01u)
    {
        for (uint32_t j = 0; j < BR_JOINT_COUNT; j++)
        {
            int16_t v = BR_ToCentiDeg(left[j]);
            frame[index++] = (uint8_t)(v & 0xFF);
            frame[index++] = (uint8_t)((v >> 8) & 0xFF);
        }
    }

    if (mask & 0x02u)
    {
        for (uint32_t j = 0; j < BR_JOINT_COUNT; j++)
        {
            int16_t v = BR_ToCentiDeg(right[j]);
            frame[index++] = (uint8_t)(v & 0xFF);
            frame[index++] = (uint8_t)((v >> 8) & 0xFF);
        }
    }

    /* CRC 覆盖 版本(2) .. payload 末尾，长度 5 + len */
    uint16_t crc = BR_Crc16(&frame[2], 5u + len);
    frame[index++] = (uint8_t)(crc & 0xFFu);
    frame[index++] = (uint8_t)((crc >> 8) & 0xFFu);

    s_seq++;

    /* 有 bsp_uart 队列时换成对应的入队函数 */
    if (HAL_UART_Transmit(&huart10, frame, (uint16_t)index, 10u) != HAL_OK)
        return -1;

    return 0;
}

/*
 * 在机械臂控制任务里按固定周期调用（例如 5~10 ms 调一次 => 100~200 Hz）。
 *
 * static void ArmTask(void *argument)
 * {
 *     for (;;)
 *     {
 *         BR_SendJointFrame(0x03u, arm_feedback_angle[larm], arm_feedback_angle[rarm]);
 *         osDelay(5);          // 200 Hz
 *     }
 * }
 *
 * 只发单臂时用 mask = 0x01 或 0x02，整帧长度随之变为 11 / 13 字节。
 */
