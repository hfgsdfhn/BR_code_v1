
#include "remote.h"
#include "stm32h7xx_hal.h"
#include <string.h>

remote_t remote = {0};

static uint8_t rx_buffer[64] = {0};
static uint16_t rx_index = 0;

static void Remote_ClearInputs(void)
{
    /* 掉线时清除持续输入，保留模式开关，避免误触发模式切换。 */
    memset(remote.key, 0, sizeof(remote.key));
    remote.shoulder_left = 0U;
    remote.shoulder_right = 0U;
    remote.joy_x = 0;
    remote.joy_y = 0;
}

static uint8_t Remote_CalcCrc8(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0x00U;
    for (uint16_t i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 0x80U)
            {
                crc = (uint8_t)((crc << 1) ^ 0x07U);
            }
            else
            {
                crc <<= 1;
            }
        }
    }
    return crc;
}

static uint8_t Remote_ParseFrame(const uint8_t *frame, uint32_t current_tick)
{
    if (frame[13] != 0x0DU || frame[14] != 0x0AU)
    {
        return 0U;
    }

    if (Remote_CalcCrc8(&frame[2], 10) != frame[12])
    {
        return 0U;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    remote.joy_x = (int16_t)((uint16_t)frame[2] | ((uint16_t)frame[3] << 8));
    remote.joy_y = (int16_t)((uint16_t)frame[4] | ((uint16_t)frame[5] << 8));

    remote.shoulder_left  = frame[6];
    remote.shoulder_right = frame[7];
    remote.switch_state   = frame[8];

    remote.key[0] = frame[9];
    remote.key[1] = frame[10];
    remote.key[2] = frame[11];

    remote.last_update_tick = current_tick;
    remote.online = 1U;
    __set_PRIMASK(primask);
    return 1U;
}

static uint8_t Remote_ProcessBuffer(uint32_t current_tick)
{
    uint8_t parsed_frames = 0U;
    uint16_t i = 0U;

    while (i + REMOTE_FRAME_LEN <= rx_index)
    {
        if (rx_buffer[i] == 0xAAU && rx_buffer[i + 1U] == 0x55U)
        {
            if (Remote_ParseFrame(&rx_buffer[i], current_tick))
            {
                parsed_frames++;
                i += REMOTE_FRAME_LEN;
            }
            else
            {
                i++;
            }
        }
        else
        {
            i++;
        }
    }

    if (i > 0U)
    {
        uint16_t remain = rx_index - i;
        if (remain > 0U)
        {
            memmove(rx_buffer, &rx_buffer[i], remain);
        }
        rx_index = remain;
    }

    return parsed_frames;
}

void Remote_Init(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    memset(&remote, 0, sizeof(remote));
    rx_index = 0U;
    __set_PRIMASK(primask);
}

uint8_t Remote_Receive(const uint8_t *data, uint16_t len)
 {
    uint8_t parsed_frames = 0U;
    uint32_t current_tick = HAL_GetTick();

    if (data == NULL || len == 0U)
    {
        return 0U;
    }

    while (len > 0U)
    {
        uint16_t available = (uint16_t)(sizeof(rx_buffer) - rx_index);
        uint16_t copy_size = (len < available) ? len : available;
        if (copy_size == 0U)
        {
            rx_index = 0U;
            break;
        }
        memcpy(&rx_buffer[rx_index], data, copy_size);
        rx_index += copy_size;
        data += copy_size;
        len = (uint16_t)(len - copy_size);

        parsed_frames += Remote_ProcessBuffer(current_tick);
    }

    return parsed_frames;
}

void Remote_RxBytes(const uint8_t *data, uint16_t len)
{
    (void)Remote_Receive(data, len);
}

void Remote_UartError(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    rx_index = 0U;
    remote.online = 0U;
    Remote_ClearInputs();
    __set_PRIMASK(primask);
}

uint8_t Remote_GetState(remote_t *state)
{
    uint32_t primask;
    uint32_t current_tick;

    if (state == NULL)
    {
        return 0U;
    }

    current_tick = HAL_GetTick();
    primask = __get_PRIMASK();
    __disable_irq();
    if ((remote.online != 0U) &&
        ((uint32_t)(current_tick - remote.last_update_tick) >= REMOTE_TIMEOUT_MS))
    {
        remote.online = 0U;
        Remote_ClearInputs();
    }
    *state = remote;
    __set_PRIMASK(primask);
    return state->online;
}

uint8_t Remote_KeyHeld(const remote_t *state, remote_key_id_t key_id)
{
    if (state == NULL || !state->online || (uint32_t)key_id >= REMOTE_KEY_COUNT)
        return 0U;
    switch (key_id)
    {
    case REMOTE_KEY_PE0: return (state->key[1] >> 7U) & 1U;
    case REMOTE_KEY_PE1: return (state->key[1] >> 6U) & 1U;
    case REMOTE_KEY_PE2: return (state->key[1] >> 5U) & 1U;
    case REMOTE_KEY_PE3: return (state->key[1] >> 2U) & 1U;
    case REMOTE_KEY_PE4: return (state->key[1] >> 3U) & 1U;
    case REMOTE_KEY_PE5: return (state->key[1] >> 4U) & 1U;
    case REMOTE_KEY_PE6: return (state->key[1] >> 1U) & 1U;
    default: return state->shoulder_right == (uint8_t)(key_id - REMOTE_KEY_SHOULDER_RIGHT_0);
    }
}

uint16_t Remote_UpperHeld(const remote_t *state)
{
    if (state == NULL || !state->online)
        return 0U;
    /* 低九位为流程键，随后五位为机械臂点动键。 */
    return (uint16_t)(state->key[0] | ((state->key[1] & 1U) << 8U) | ((state->key[2] & 0x1FU) << 9U));
}

uint16_t Remote_Released(uint16_t *previous_held, uint16_t held, uint8_t online)
{
    /* 各任务独立保存历史，离线时清除历史且不产生松键事件。 */
    const uint16_t released = online ? (uint16_t)(*previous_held & ~held) : 0U;
    *previous_held = online ? held : 0U;
    return released;
}
