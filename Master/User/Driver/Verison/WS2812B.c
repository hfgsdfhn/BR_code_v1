#include "WS2812B.h"
#include "core_cm7.h"
#include <string.h>
#include <math.h>

#define WS2812B_TOTAL_BUFFER_SIZE \
    (WS2812B_MAX_LEDS * WS2812B_BITS_PER_LED + WS2812B_RESET_SLOTS)

WS2812B_HandleTypeDef LEDStrip;
volatile uint8_t LEDStrip_R = 255U;
volatile uint8_t LEDStrip_G = 160U;
volatile uint8_t LEDStrip_B = 40U;
volatile float LEDStrip_Brightness = 0.005f;

__ALIGNED(32) static uint16_t ws2812b_dma_buffer[WS2812B_TOTAL_BUFFER_SIZE];
static uint8_t ws2812b_colors[WS2812B_MAX_LEDS][3];

static void ws2812b_encode_byte(uint16_t *destination, uint8_t value)
{
    for (uint8_t bit = 0U; bit < 8U; bit++)
    {
        destination[bit] = ((value & (uint8_t)(0x80U >> bit)) != 0U) ?
                           WS2812B_PWM_HIGH : WS2812B_PWM_LOW;
    }
}

static void ws2812b_rebuild_buffer(void)
{
    uint16_t index = 0U;

    memset(ws2812b_dma_buffer, 0, sizeof(ws2812b_dma_buffer));

    for (uint16_t led = 0U; led < LEDStrip.led_count; led++)
    {
        /* WS2812B transmits color bytes in GRB order. */
        ws2812b_encode_byte(&ws2812b_dma_buffer[index], ws2812b_colors[led][1]);
        index += 8U;
        ws2812b_encode_byte(&ws2812b_dma_buffer[index], ws2812b_colors[led][0]);
        index += 8U;
        ws2812b_encode_byte(&ws2812b_dma_buffer[index], ws2812b_colors[led][2]);
        index += 8U;
    }
}

static void ws2812b_clean_cache(const void *address, uint32_t size)
{
    uintptr_t start = (uintptr_t)address & ~(uintptr_t)31U;
    uintptr_t end = ((uintptr_t)address + size + 31U) & ~(uintptr_t)31U;

    SCB_CleanDCache_by_Addr((uint32_t *)start, (int32_t)(end - start));
}

void WS2812B_Init(WS2812B_HandleTypeDef *strip,
                 TIM_HandleTypeDef *timer,
                 uint32_t channel,
                 uint16_t led_count)
{
    if ((strip == NULL) || (timer == NULL) ||
        (led_count == 0U) || (led_count > WS2812B_MAX_LEDS))
    {
        return;
    }

    strip->timer = timer;
    strip->channel = channel;
    strip->led_count = led_count;
    strip->dma_buffer = ws2812b_dma_buffer;
    strip->dma_length = (uint16_t)(WS2812B_RESET_SLOTS +
                                   led_count * WS2812B_BITS_PER_LED);
    strip->initialized = 1U;

    memset(ws2812b_colors, 0, sizeof(ws2812b_colors));
    ws2812b_rebuild_buffer();
    __HAL_TIM_SET_COMPARE(strip->timer, strip->channel, 0U);
    ws2812b_clean_cache(strip->dma_buffer,
                        (uint32_t)strip->dma_length * sizeof(uint16_t));
}

void LEDStrip_setcolor(WS2812B_HandleTypeDef *strip,
                  uint16_t start_led,
                  uint16_t end_led,
                  uint8_t red,
                  uint8_t green,
                  uint8_t blue,
                  float brightness)
{
    if ((strip == NULL) || (strip != &LEDStrip) ||
        (strip->initialized == 0U) ||
        (start_led == 0U) || (start_led > end_led) ||
        (end_led > strip->led_count))
    {
        return;
    }

    if (!isfinite(brightness)) brightness = 0.0f;
    if (brightness < 0.0f) brightness = 0.0f;
    if (brightness > 1.0f) brightness = 1.0f;
    red = (uint8_t)((float)red * brightness + 0.5f);
    green = (uint8_t)((float)green * brightness + 0.5f);
    blue = (uint8_t)((float)blue * brightness + 0.5f);

    (void)HAL_TIM_PWM_Stop_DMA(strip->timer, strip->channel);
    __HAL_TIM_SET_COMPARE(strip->timer, strip->channel, 0U);

    for (uint16_t led = start_led - 1U; led < end_led; led++)
    {
        ws2812b_colors[led][0] = red;
        ws2812b_colors[led][1] = green;
        ws2812b_colors[led][2] = blue;
    }

    ws2812b_rebuild_buffer();
    ws2812b_clean_cache(strip->dma_buffer,
                        (uint32_t)strip->dma_length * sizeof(uint16_t));

    if (HAL_TIM_PWM_Start_DMA(strip->timer,
                                strip->channel,
                                (uint32_t *)strip->dma_buffer,
                                strip->dma_length) != HAL_OK)
    {
        __HAL_TIM_SET_COMPARE(strip->timer, strip->channel, 0U);
    }
}














