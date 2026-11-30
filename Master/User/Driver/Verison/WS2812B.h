#ifndef WS2812B_H
#define WS2812B_H

#include <stdint.h>
#include "tim.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WS2812B_MAX_LEDS       64U
#define WS2812B_RESET_SLOTS    80U
#define WS2812B_BITS_PER_LED   24U
#define WS2812B_PWM_PERIOD     343U
#define WS2812B_PWM_LOW        96U
#define WS2812B_PWM_HIGH       192U

typedef struct
{
    TIM_HandleTypeDef *timer;
    uint32_t channel;
    uint16_t led_count;
    uint16_t *dma_buffer;
    uint16_t dma_length;
    uint8_t initialized;
} WS2812B_HandleTypeDef;

extern WS2812B_HandleTypeDef LEDStrip;
extern volatile uint8_t LEDStrip_R;
extern volatile uint8_t LEDStrip_G;
extern volatile uint8_t LEDStrip_B;
extern volatile float LEDStrip_Brightness;

void WS2812B_Init(WS2812B_HandleTypeDef *strip,
                 TIM_HandleTypeDef *timer,
                 uint32_t channel,
                 uint16_t led_count);

void LEDStrip_setcolor(WS2812B_HandleTypeDef *strip,
                  uint16_t start_led,
                  uint16_t end_led,
                  uint8_t red,
                  uint8_t green,
                  uint8_t blue,
                  float brightness);

#ifdef __cplusplus
}
#endif

#endif



