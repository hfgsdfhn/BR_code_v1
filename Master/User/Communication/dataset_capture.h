#ifndef DATASET_CAPTURE_H
#define DATASET_CAPTURE_H
#include <stdint.h>
void DatasetCapture_Poll(uint8_t switch_state, uint8_t key_pd14, float vx, float vy, float vw);
#endif
