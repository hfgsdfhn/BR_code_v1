#ifndef LED_STATUS_H
#define LED_STATUS_H

#include <stdint.h>
#include "gpio.h"
#include "WS2812B.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint8_t red;
    uint8_t green;
    uint8_t blue;
    float brightness;
} LEDStatus_Color;

/* Ordered from low brightness to high brightness. */
static const LEDStatus_Color LEDStatus_ColorTable[] =
{
    {255U,   40U, 120U, 0.3f}, /* Rose */
    {255U,    0U, 180U, 0.3f}, /* Neon magenta */

    {255U, 160U,  40U, 0.5f}, /* Amber */
    {255U,  90U,  20U, 0.5f}, /* Sunset orange */
    {255U, 140U, 110U, 0.5f}, /* Peach */
    {255U, 200U, 120U, 0.5f}, /* Champagne gold */

    {255U, 128U,   0U, 0.6f}, /* Orange */
    {255U, 105U, 180U, 0.6f}, /* Pink */
    {255U,   0U, 100U, 0.6f}, /* Rose */
    {135U, 206U, 235U, 0.6f}, /* Sky */
    {  0U, 150U, 255U, 0.6f}, /* Lake blue */

    {120U, 200U, 255U, 0.7f}, /* Ice blue */
    { 30U,  80U, 255U, 0.7f}, /* Royal blue */
    { 90U, 220U, 220U, 0.7f}, /* Tiffany blue */
    {100U, 255U, 180U, 0.7f}, /* Mint green */

    {150U,  80U, 255U, 0.8f}, /* Violet */
    {170U, 140U, 255U, 0.8f}, /* Lavender */

    {255U, 255U, 255U, 1.0f}  /* White, initial state */
};

#define LED_STATUS_COLOR_COUNT \
    ((uint8_t)(sizeof(LEDStatus_ColorTable) / sizeof(LEDStatus_ColorTable[0])))

static uint8_t LEDStatus_CurrentIndex = LED_STATUS_COLOR_COUNT - 1U;
static uint8_t LEDStatus_LastButtonState;

static inline void LEDStatus_ApplyCurrent(void)
{
    const LEDStatus_Color *color = &LEDStatus_ColorTable[LEDStatus_CurrentIndex];

    LEDStrip_setcolor(&LEDStrip,
                      1U,
                      20U,
                      color->red,
                      color->green,
                      color->blue,
                      color->brightness);
}

/* Call periodically from a task. A press is accepted only when PA6 is high,
   PA5 is low, and PD14 changes from low to high. */
static inline void LEDStatus_Update(void)
{
    uint8_t enable = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6) == GPIO_PIN_SET) &&
                     (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5) == GPIO_PIN_RESET);
    uint8_t button = (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_14) == GPIO_PIN_SET);

    if ((enable != 0U) && (button != 0U) && (LEDStatus_LastButtonState == 0U))
    {
        LEDStatus_CurrentIndex++;
        if (LEDStatus_CurrentIndex >= LED_STATUS_COLOR_COUNT)
        {
            LEDStatus_CurrentIndex = 0U;
        }
        LEDStatus_ApplyCurrent();
    }

    LEDStatus_LastButtonState = button;
}

#ifdef __cplusplus
}
#endif

#endif
