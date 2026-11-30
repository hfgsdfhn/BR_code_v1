#ifndef GUANGDIAN_H
#define GUANGDIAN_H

#include <stdint.h>

extern uint8_t guangdian_state;

void guangdian_rx(const uint8_t *data, uint16_t len);
#endif

