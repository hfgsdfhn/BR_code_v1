#ifndef DATASET_CAPTURE_H
#define DATASET_CAPTURE_H
#include <stdint.h>
#include "remote.h"

#define DATASET_MAGIC 0x44535431UL
typedef struct __attribute__((packed)) { uint32_t magic,tick; float radar_x,radar_y,radar_z,yaw,vx,vy,vw,left[5],right[5]; uint16_t crc; } dataset_frame_t;


void DatasetCapture_Poll(const remote_t *state, float vx, float vy, float vw);
void DatasetCapture_OnRx(const uint8_t *data, uint16_t len);
#endif
