#include "guangdian.h"

#include <stddef.h>

uint8_t guangdian_state = 0;
volatile uint8_t guangdian_wusheshi_debug = 0;

void guangdian_rx(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0) return;

    guangdian_state = data[len - 1];
    guangdian_wusheshi_debug = (uint8_t)WUSESHI_JIGUANG;
}