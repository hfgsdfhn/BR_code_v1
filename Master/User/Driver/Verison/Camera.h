#ifndef CAMERA_H
#define CAMERA_H

#include <stdint.h>

typedef struct
{
    uint32_t valid;
    uint32_t sequence;
    uint64_t pose_time_us;
    float x_m;
    float y_m;
    float z_m;
    float yaw_deg;
    uint8_t color;
    uint8_t arm_id;
    uint32_t last_rx_ms;
    uint32_t accepted;
    uint32_t drop_order;
} camera_pose_state_t;

extern volatile camera_pose_state_t g_camera_sky[2];
extern volatile camera_pose_state_t g_camera_block;

void Camera_Init(void);
void Camera_UpdateSky(uint32_t now_ms, uint32_t sequence,
                      const uint8_t *payload, uint16_t payload_length);
void Camera_UpdateBlock(uint32_t now_ms, uint32_t sequence,
                        const uint8_t *payload, uint16_t payload_length);
void Camera_Poll(uint32_t now_ms);

#endif
