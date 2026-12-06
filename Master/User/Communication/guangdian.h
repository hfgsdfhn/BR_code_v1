#ifndef GUANGDIAN_H
#define GUANGDIAN_H

#include <stdint.h>

extern uint8_t guangdian_state;
extern volatile uint8_t guangdian_wusheshi_debug;

#define LEFT_JIGUANG ((((guangdian_state >> 7U) & 0x01U) == 0U) ? 1U : 0U)
#define RIGTH_JIGUANG ((((guangdian_state >> 6U) & 0x01U) == 1U) ? 1U : 0U)
#define WUSESHI_JIGUANG (((guangdian_state >> 4U) & 0x01U) != 0U)

void guangdian_rx(const uint8_t *data, uint16_t len);
#endif
