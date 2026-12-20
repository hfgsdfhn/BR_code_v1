#include "Camera.h"

#include <string.h>

#define CAMERA_POSE_TIMEOUT_MS 500U
#define CAMERA_RAD_TO_DEG 57.295779513f

volatile camera_pose_state_t g_camera_sky[2];
volatile camera_pose_state_t g_camera_block;

static uint32_t Camera_ReadU32BE(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24U) | ((uint32_t)p[1] << 16U) |
           ((uint32_t)p[2] << 8U) | (uint32_t)p[3];
}

static uint64_t Camera_ReadU64BE(const uint8_t *p)
{
    return ((uint64_t)Camera_ReadU32BE(p) << 32U) |
           (uint64_t)Camera_ReadU32BE(p + 4U);
}

static float Camera_ReadFloatBE(const uint8_t *p)
{
    uint32_t raw = Camera_ReadU32BE(p);
    float value;
    memcpy(&value, &raw, sizeof(value));
    return value;
}

static int32_t Camera_ReadI32BE(const uint8_t *p)
{
    return (int32_t)Camera_ReadU32BE(p);
}

void Camera_Init(void)
{
    memset((void *)&g_camera_sky, 0, sizeof(g_camera_sky));
    memset((void *)&g_camera_block, 0, sizeof(g_camera_block));
}

void Camera_UpdateSky(uint32_t now_ms, uint32_t sequence,
                     const uint8_t *payload, uint16_t payload_length)
{
    camera_pose_state_t *state;
    uint8_t arm_id;
    uint64_t timestamp;

    if (payload == 0 || payload_length != 26U)
        return;
    arm_id = payload[25];
    if (arm_id > 1U)
        return;
    state = (camera_pose_state_t *)&g_camera_sky[arm_id];
    timestamp = Camera_ReadU64BE(&payload[0]);
    if (state->accepted != 0U && timestamp <= state->pose_time_us)
    {
        state->drop_order++;
        return;
    }
    if (payload[24] != 0x52U && payload[24] != 0x42U && payload[24] != 0x00U)
        return;
    state->pose_time_us = timestamp;
    state->x_m = -Camera_ReadFloatBE(&payload[8]) * 100.0f;
    state->y_m = Camera_ReadFloatBE(&payload[12]) * 100.0f;
    state->z_m = Camera_ReadFloatBE(&payload[16]) * 100.0f + 10.0f;
    state->yaw_deg = ((float)Camera_ReadI32BE(&payload[20]) / 1000000.0f) * CAMERA_RAD_TO_DEG;
    state->color = payload[24];
    state->arm_id = payload[25];
    state->sequence = sequence;
    state->last_rx_ms = now_ms;
    state->valid = 1U;
    state->accepted++;
}

void Camera_UpdateBlock(uint32_t now_ms, uint32_t sequence,
                       const uint8_t *payload, uint16_t payload_length)
{
    camera_pose_state_t *state = (camera_pose_state_t *)&g_camera_block;
    uint64_t timestamp;

    if (payload == 0 || payload_length != 25U)
        return;
    timestamp = Camera_ReadU64BE(&payload[0]);
    if (state->accepted != 0U && timestamp <= state->pose_time_us)
    {
        state->drop_order++;
        return;
    }
    if (payload[24] != 0x52U && payload[24] != 0x42U)
        return;
    state->pose_time_us = timestamp;
    state->x_m = Camera_ReadFloatBE(&payload[8]);
    state->y_m = Camera_ReadFloatBE(&payload[12]);
    state->z_m = Camera_ReadFloatBE(&payload[16]);
    state->yaw_deg = Camera_ReadFloatBE(&payload[20]) * CAMERA_RAD_TO_DEG;
    state->color = payload[24];
    state->sequence = sequence;
    state->last_rx_ms = now_ms;
    state->valid = 1U;
    state->accepted++;
}

void Camera_Poll(uint32_t now_ms)
{
    for (uint8_t arm = 0U; arm < 2U; ++arm)
    {
        if (g_camera_sky[arm].valid != 0U &&
            (uint32_t)(now_ms - g_camera_sky[arm].last_rx_ms) > CAMERA_POSE_TIMEOUT_MS)
            g_camera_sky[arm].valid = 0U;
    }
    if (g_camera_block.valid != 0U &&
        (uint32_t)(now_ms - g_camera_block.last_rx_ms) > CAMERA_POSE_TIMEOUT_MS)
        g_camera_block.valid = 0U;
}
