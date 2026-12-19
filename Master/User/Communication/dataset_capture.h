#ifndef DATASET_CAPTURE_H
#define DATASET_CAPTURE_H
#include <stdint.h>
void DatasetCapture_Poll(uint8_t switch_state, uint8_t key_pd14, float vx, float vy, float vw);
void DatasetCapture_OnRx(const uint8_t *data, uint16_t len);
#endif
