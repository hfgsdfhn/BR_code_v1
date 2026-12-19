#include "WS2812B.h"
#include <math.h>
#include <string.h>
#include "core_cm7.h"
__ALIGNED(32) static uint16_t ws2812b_buf[WS2812B_LED_NUM * 24U + 80U];
static uint8_t ws2812b_color[WS2812B_LED_NUM][3];
WS2812B ws2812b;
WS2812B LEDStrip;
volatile uint8_t LEDStrip_R = 255U, LEDStrip_G = 160U, LEDStrip_B = 40U;
volatile float LEDStrip_Brightness = 0.1f;
static void WS2812B_Encode(uint16_t *buf, uint8_t data) {
  for (uint8_t bit = 0U; bit < 8U; bit++)
    buf[bit] = ((data & (0x80U >> bit)) != 0U) ? ws2812b.high : ws2812b.low;
}
void WS2812B_Init(WS2812B *ws, uint16_t leds) {
  uint32_t period = (uint32_t)htim1.Init.Period + 1U;
  ws->htim = &htim1;
  ws->leds = (leds > WS2812B_LED_NUM) ? WS2812B_LED_NUM : leds;
  ws->buf = ws2812b_buf;
  ws->len = (uint16_t)(ws->leds * 24U + 80U);
  ws->low = (uint16_t)(period * 28U / 100U);
  ws->high = (uint16_t)(period * 56U / 100U);
  ws2812b = *ws;
  ws2812b = *ws;
  memset(ws2812b_color, 0, sizeof(ws2812b_color));
  __HAL_TIM_DISABLE(&htim1);
  SET_BIT(TIM1->CCER, TIM_CCER_CC2E);
  __HAL_TIM_MOE_ENABLE(&htim1);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  __HAL_TIM_DISABLE_DMA(&htim1, TIM_DMA_CC2);
}
void WS2812B_SetPixel(WS2812B *ws, uint16_t i, uint8_t r, uint8_t g,
                      uint8_t b) {
  if (i >= ws->leds)
    return;
  ws2812b_color[i][0] = g;
  ws2812b_color[i][1] = r;
  ws2812b_color[i][2] = b;
}
void WS2812B_SetAll(WS2812B *ws, uint8_t r, uint8_t g, uint8_t b) {
  for (uint16_t i = 0U; i < ws->leds; i++)
    WS2812B_SetPixel(ws, i, r, g, b);
}
void WS2812B_Clear(WS2812B *ws) { WS2812B_SetAll(ws, 0U, 0U, 0U); }
void WS2812B_Show(WS2812B *ws) {
  DMA_HandleTypeDef *hdma = ws->htim->hdma[TIM_DMA_ID_CC2];
  uint16_t n = 0U;
  if (hdma == NULL)
    return;
  for (uint16_t i = 0U; i < ws->leds; i++) {
    WS2812B_Encode(&ws->buf[n], ws2812b_color[i][0]);
    n += 8U;
    WS2812B_Encode(&ws->buf[n], ws2812b_color[i][1]);
    n += 8U;
    WS2812B_Encode(&ws->buf[n], ws2812b_color[i][2]);
    n += 8U;
  }
  while (n < ws->len)
    ws->buf[n++] = 0U;
  __HAL_TIM_DISABLE(ws->htim);
  __HAL_TIM_SET_COUNTER(ws->htim, 0U);
  __HAL_TIM_SET_COMPARE(ws->htim, TIM_CHANNEL_2, 0U);
  SET_BIT(TIM1->CCER, TIM_CCER_CC2E);
  __HAL_TIM_MOE_ENABLE(ws->htim);
  SET_BIT(TIM1->CCER, TIM_CCER_CC2E);
  __HAL_TIM_MOE_ENABLE(ws->htim);
  (void)HAL_DMA_Abort(hdma);
  __HAL_TIM_ENABLE_DMA(ws->htim, TIM_DMA_CC2);
  (void)HAL_DMA_Start(hdma, (uint32_t)ws->buf, (uint32_t)&TIM1->CCR2, ws->len);
  __HAL_TIM_ENABLE(ws->htim);
  (void)HAL_DMA_PollForTransfer(hdma, HAL_DMA_FULL_TRANSFER, 10U);
  __HAL_TIM_DISABLE(ws->htim);
  __HAL_TIM_DISABLE_DMA(ws->htim, TIM_DMA_CC2);
  TIM1->CCR2 = 0U;
}
void LEDStrip_setcolor(WS2812B *ws, uint16_t start_led, uint16_t end_led,
                       uint8_t r, uint8_t g, uint8_t b, float brightness) {
  if (!isfinite(brightness))
    brightness = 0.0f;
  if (brightness < 0.0f)
    brightness = 0.0f;
  if (brightness > 1.0f)
    brightness = 1.0f;
  r = (uint8_t)(r * brightness + 0.5f);
  g = (uint8_t)(g * brightness + 0.5f);
  b = (uint8_t)(b * brightness + 0.5f);
  for (uint16_t i = start_led - 1U; i < end_led && i < ws->leds; i++)
    WS2812B_SetPixel(ws, i, r, g, b);
  WS2812B_Show(ws);
}