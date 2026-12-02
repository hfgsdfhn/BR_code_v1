#ifndef LED_STATUS_H
#define LED_STATUS_H

#include <stdint.h>
#include "gpio.h"
#include "WS2812B.h"
#include "remote.h"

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
    {255U,   40U, 120U, 0.01f}, /* Rose */
    {255U,    0U, 180U, 0.05f}, /* Neon magenta */

    {255U, 160U,  40U, 0.01f}, /* Amber */
    {255U,  90U,  20U, 0.05f}, /* Sunset orange */
    {255U, 140U, 110U, 0.01f}, /* Peach */
    {255U, 200U, 120U, 0.05f}, /* Champagne gold */

    {255U, 128U,   0U, 0.05f}, /* Orange */
    {255U, 105U, 180U, 0.05f}, /* Pink */
    {255U,   0U, 100U, 0.05f}, /* Rose */
    {135U, 206U, 235U, 0.05f}, /* Sky */
    {  0U, 150U, 255U, 0.05f}, /* Lake blue */

    {120U, 200U, 255U, 0.01f}, /* Ice blue */
    { 30U,  80U, 255U, 0.01f}, /* Royal blue */
    { 90U, 220U, 220U, 0.01f}, /* Tiffany blue */
    {100U, 255U, 180U, 0.01f}, /* Mint green */

    {150U,  80U, 255U, 0.01f}, /* Violet */
    {170U, 140U, 255U, 0.01f}, /* Lavender */

    {255U, 255U, 255U, 0.0f}  /* White, initial state */
};

#define LED_STATUS_COLOR_COUNT \
    ((uint8_t)(sizeof(LEDStatus_ColorTable) / sizeof(LEDStatus_ColorTable[0])))

static uint8_t LEDStatus_CurrentIndex;
static uint8_t LEDStatus_LibraryActive;
static uint8_t LEDStatus_LastButtonState;
static uint8_t LEDStatus_ButtonStateInitialized;

#define LED_STATUS_BUTTON_ACTIVE_LEVEL GPIO_PIN_RESET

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
   PA5 is low, and PD14 changes to its active level. */
static inline void LEDStatus_Update(const remote_t *remote)
{
    uint8_t pa6_high;
    uint8_t pa5_low;
    uint8_t button_pressed;

    if (remote == NULL)
    {
        return;
    }

    pa6_high = ((remote->switch_state & (1U << 0U)) == 0U) ? 1U : 0U;
    pa5_low = ((remote->switch_state & (1U << 1U)) != 0U) ? 1U : 0U;
    button_pressed = (uint8_t)((remote->key[0] >> 4U) & 0x01U);
    /* Synchronize the initial remote state without treating it as a press. */
    if (LEDStatus_ButtonStateInitialized == 0U)
    {
        LEDStatus_LastButtonState = button_pressed;
        LEDStatus_ButtonStateInitialized = 1U;
        return;
    }

    if ((pa6_high != 0U) && (pa5_low != 0U) &&
        (button_pressed != 0U) && (LEDStatus_LastButtonState == 0U))
    {
        if (LEDStatus_LibraryActive != 0U)
        {
            LEDStatus_CurrentIndex++;
            if (LEDStatus_CurrentIndex >= LED_STATUS_COLOR_COUNT)
            {
                LEDStatus_CurrentIndex = 0U;
            }
        }
        else
        {
            LEDStatus_CurrentIndex = 0U;
            LEDStatus_LibraryActive = 1U;
        }
        LEDStatus_ApplyCurrent();
    }

    LEDStatus_LastButtonState = button_pressed;
}

#ifdef __cplusplus
}
#endif

#endif
