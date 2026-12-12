
#include "remote.h"
#include "stm32h7xx_hal.h"
#include <string.h>

remote_t remote = {0};

#define REMOTE_FRAME_LEN 15U
#define REMOTE_TIMEOUT_MS 100U
static uint8_t rx_buffer[64] = {0};
static uint16_t rx_index = 0;

/* ---- PD3~PD7 消抖后的按键值：0 = 未按下，1 = 按下 ---- */
volatile uint8_t key_pd3 = 0U;
volatile uint8_t key_pd4 = 0U;
volatile uint8_t key_pd5 = 0U;
volatile uint8_t key_pd6 = 0U;
volatile uint8_t key_pd7 = 0U;

typedef struct
{
    uint8_t count;
    uint8_t state;
} remote_key_db_t;

static remote_key_db_t key_db[5] = {{0U, 0U}, {0U, 0U}, {0U, 0U}, {0U, 0U}, {0U, 0U}};

static void Remote_DebounceKey(remote_key_db_t *db, uint8_t raw, volatile uint8_t *out)
{
    if (raw != 0U)
    {
        if (db->count < REMOTE_KEY_DEBOUNCE_FRAMES)
        {
            db->count++;
            if (db->count >= REMOTE_KEY_DEBOUNCE_FRAMES)
            {
                db->state = 1U;
            }
        }
    }
    else
    {
        if (db->count > 0U)
        {
            db->count--;
            if (db->count == 0U)
            {
                db->state = 0U;
            }
        }
    }

    *out = db->state;
}

static void Remote_UpdateDebouncedKeys(uint8_t keys_byte)
{
    Remote_DebounceKey(&key_db[0], (uint8_t)((keys_byte >> 0) & 0x01U), &key_pd3);
    Remote_DebounceKey(&key_db[1], (uint8_t)((keys_byte >> 1) & 0x01U), &key_pd4);
    Remote_DebounceKey(&key_db[2], (uint8_t)((keys_byte >> 2) & 0x01U), &key_pd5);
    Remote_DebounceKey(&key_db[3], (uint8_t)((keys_byte >> 3) & 0x01U), &key_pd6);
    Remote_DebounceKey(&key_db[4], (uint8_t)((keys_byte >> 4) & 0x01U), &key_pd7);
}

static void Remote_ResetDebouncedKeys(void)
{
    memset(key_db, 0, sizeof(key_db));
    key_pd3 = 0U;
    key_pd4 = 0U;
    key_pd5 = 0U;
    key_pd6 = 0U;
    key_pd7 = 0U;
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
    Remote_UpdateDebouncedKeys(remote.key[2]);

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
    Remote_ResetDebouncedKeys();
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
    Remote_ResetDebouncedKeys();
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
        Remote_ResetDebouncedKeys();
    }
    *state = remote;
    __set_PRIMASK(primask);
    return state->online;
}

uint8_t key_is_pressed(remote_key_id_t key_id)
{
    static struct
    {
        uint8_t candidate;
        uint8_t stable;
    } key_state[REMOTE_KEY_COUNT];
    uint8_t pressed;

    if ((uint32_t)key_id >= (uint32_t)REMOTE_KEY_COUNT)
    {
        return 0U;
    }

    switch (key_id)
    {
        case REMOTE_KEY_PE0:
            pressed = KEY_PE0;
            break;
        case REMOTE_KEY_PE1:
            pressed = KEY_PE1;
            break;
        case REMOTE_KEY_PE2:
            pressed = KEY_PE2;
            break;
        case REMOTE_KEY_PE3:
            pressed = KEY_PE3;
            break;
        case REMOTE_KEY_PE4:
            pressed = KEY_PE4;
            break;
        case REMOTE_KEY_PE5:
            pressed = KEY_PE5;
            break;
        case REMOTE_KEY_PE6:
            pressed = KEY_PE6;
            break;
        case REMOTE_KEY_SHOULDER_RIGHT_0:
            pressed = (uint8_t)(remote.shoulder_right == 0U);
            break;
        case REMOTE_KEY_SHOULDER_RIGHT_1:
            pressed = (uint8_t)(remote.shoulder_right == 1U);
            break;
        case REMOTE_KEY_SHOULDER_RIGHT_2:
            pressed = (uint8_t)(remote.shoulder_right == 2U);
            break;
        case REMOTE_KEY_SHOULDER_RIGHT_3:
            pressed = (uint8_t)(remote.shoulder_right == 3U);
            break;
        default:
            return 0U;
    }

    pressed = (pressed != 0U) ? 1U : 0U;
    if (pressed != key_state[key_id].candidate)
    {
        key_state[key_id].candidate = pressed;
        return 0U;
    }

    if (pressed != key_state[key_id].stable)
    {
        key_state[key_id].stable = pressed;
        return pressed;
    }

    return 0U;
}
