#ifndef GUANGDIAN_H
#define GUANGDIAN_H

#include <stdint.h>

extern uint8_t guangdian_state;

#define LEFT_JIGUANG (guangdian_state >>7) && 0x01
#define RIGTH_JIGUANG (guangdian_state >>6) && 0x01
#define WUSESHI_JIGUANG (((guangdian_state >> 5U) & 0x01U) != 0U)

void guangdian_rx(const uint8_t *data, uint16_t len);
#endif
