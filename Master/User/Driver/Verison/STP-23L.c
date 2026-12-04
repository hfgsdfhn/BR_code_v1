#include "STP-23L.h"
#include <string.h>


static uint16_t ReadU16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8U);
}

static uint32_t ReadU32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8U) | ((uint32_t)p[2] << 16U) | ((uint32_t)p[3] << 24U);
}

static void KeepHeader(STP23L_Handle *h) {
    uint16_t n = 0U, i = STP23L_FRAME_SIZE;
    while (i > 0U && n < STP23L_HEADER_SIZE && h->frame[i - 1U] == STP23L_HEADER_BYTE) {
        --i;
        ++n;
    }
    for (i = 0U; i < n; ++i)
        h->frame[i] = STP23L_HEADER_BYTE;
    h->index = n;
}

static uint8_t ValidFrame(STP23L_Handle *h) {
    uint8_t sum = STP23L_CHECKSUM_SEED;
    uint16_t i;
    if (h->frame[4] != STP23L_DEVICE_ADDRESS || h->frame[5] != STP23L_DISTANCE_COMMAND || ReadU16(&h->frame[6]) != 0U ||
        ReadU16(&h->frame[8]) != STP23L_DATA_SIZE) {
        ++h->stats.format_error_count;
        return 0U;
    }
    for (i = STP23L_DATA_OFFSET; i < STP23L_CHECKSUM_OFFSET; ++i)
        sum = (uint8_t)(sum + h->frame[i]);
    if (sum != h->frame[STP23L_CHECKSUM_OFFSET]) {
        ++h->stats.checksum_error_count;
        return 0U;
    }
    return 1U;
}

static void DecodeFrame(STP23L_Handle *h) {
    uint32_t i;
    uint16_t o;
    for (i = 0U; i < STP23L_POINT_COUNT; ++i) {
        o = (uint16_t)(STP23L_DATA_OFFSET + i * STP23L_POINT_SIZE);
        h->latest_frame.points[i].distance_mm = (int16_t)ReadU16(&h->frame[o]);
        h->latest_frame.points[i].noise = ReadU16(&h->frame[o + 2U]);
        h->latest_frame.points[i].peak = ReadU32(&h->frame[o + 4U]);
        h->latest_frame.points[i].confidence = h->frame[o + 8U];
        h->latest_frame.points[i].integration_count = ReadU32(&h->frame[o + 9U]);
        h->latest_frame.points[i].temperature_reference = (int16_t)ReadU16(&h->frame[o + 13U]);
    }
    h->latest_frame.sensor_timestamp = ReadU32(&h->frame[STP23L_TIMESTAMP_OFFSET]);
    h->latest_frame.received_tick = HAL_GetTick();
    h->latest_frame.frame_number = ++h->stats.valid_frame_count;
    h->stats.last_frame_tick = h->latest_frame.received_tick;
}

void STP23L_Init(STP23L_Handle *h) {
    if (h != NULL)
        memset(h, 0, sizeof(*h));
}

void STP23L_Reset(STP23L_Handle *h) {
    if (h != NULL)
    h->index = 0U;
}

uint32_t STP23L_ParseBytes(STP23L_Handle *h, const uint8_t *data, uint16_t size) {
    uint16_t i;
    uint32_t accepted_frames = 0U;
    if (h == NULL || data == NULL)
        return 0U;
    for (i = 0U; i < size; ++i) {
        uint8_t b = data[i];
        if (h->index < STP23L_HEADER_SIZE) {
            if (b == STP23L_HEADER_BYTE)
                h->frame[h->index++] = b;
            else
                h->index = 0U;
            continue;
        }
        h->frame[h->index++] = b;
        if (h->index < STP23L_FRAME_SIZE)
            continue;
        if (ValidFrame(h) != 0U) {
            DecodeFrame(h);
            ++accepted_frames;
            h->index = 0U;
        } else
            KeepHeader(h);
    }
    return accepted_frames;
}

uint8_t STP23L_GetLatestFrame(const STP23L_Handle *h, STP23L_Frame *f) {
    if (h == NULL || f == NULL || h->stats.valid_frame_count == 0U)
        return 0U;
    *f = h->latest_frame;
    return 1U;
}

uint8_t STP23L_GetAverageDistance(const STP23L_Handle *h, uint8_t min_conf, uint16_t *out) {
    STP23L_Frame f;
    uint32_t sum = 0U, count = 0U, i;
    if (out == NULL || STP23L_GetLatestFrame(h, &f) == 0U)
        return 0U;
    for (i = 0U; i < STP23L_POINT_COUNT; ++i)
        if (f.points[i].distance_mm > 0 && f.points[i].confidence >= min_conf) {
            sum += (uint16_t)f.points[i].distance_mm;
            ++count;
        }
    if (count == 0U)
        return 0U;
    *out = (uint16_t)(sum / count);
    return 1U;
}

uint8_t STP23L_IsOnline(const STP23L_Handle *h, uint32_t timeout) {
    return (uint8_t)(h != NULL && h->stats.valid_frame_count != 0U &&
                     (uint32_t)(HAL_GetTick() - h->stats.last_frame_tick) <= timeout);
}

void STP23L_GetStats(const STP23L_Handle *h, STP23L_Stats *s) {
    if (h != NULL && s != NULL)
        *s = h->stats;
}
