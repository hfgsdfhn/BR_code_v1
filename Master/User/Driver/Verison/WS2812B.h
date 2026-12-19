#ifndef WS2812B_H
#define WS2812B_H
#include "main.h"
#include "tim.h"
#define WS2812B_LED_NUM 28U
#define WS2812B_RESET_SLOTS 80U
#define WS2812B_BITS_PER_LED 24U
#define WS2812B_PWM_LOW 96U
#define WS2812B_PWM_HIGH 192U
typedef struct { TIM_HandleTypeDef *htim; uint16_t leds; uint16_t *buf; uint16_t len; uint16_t low; uint16_t high; } WS2812B;
extern WS2812B ws2812b;
extern WS2812B LEDStrip;
extern volatile uint8_t LEDStrip_R, LEDStrip_G, LEDStrip_B;
extern volatile float LEDStrip_Brightness;
void WS2812B_Init(WS2812B *ws, uint16_t leds);
void WS2812B_SetPixel(WS2812B *ws, uint16_t i, uint8_t r, uint8_t g, uint8_t b);
void WS2812B_SetAll(WS2812B *ws, uint8_t r, uint8_t g, uint8_t b);
void WS2812B_Clear(WS2812B *ws);
void WS2812B_Show(WS2812B *ws);
void LEDStrip_setcolor(WS2812B *ws, uint16_t start_led, uint16_t end_led, uint8_t r, uint8_t g, uint8_t b, float brightness);
#endif