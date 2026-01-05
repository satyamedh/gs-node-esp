#include "packets_payload_sync.h"

#include <stddef.h>
#include <string.h>

static inline void write_u16_le(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFFu);
    dst[1] = (uint8_t)((value >> 8) & 0xFFu);
}

static inline uint16_t read_u16_le(const uint8_t *src)
{
    return (uint16_t)(src[0]) | (uint16_t)(src[1] << 8);
}

static inline void write_u32_le(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value & 0xFFu);
    dst[1] = (uint8_t)((value >> 8) & 0xFFu);
    dst[2] = (uint8_t)((value >> 16) & 0xFFu);
    dst[3] = (uint8_t)((value >> 24) & 0xFFu);
}

static inline uint32_t read_u32_le(const uint8_t *src)
{
    return ((uint32_t)src[0]) |
           ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) |
           ((uint32_t)src[3] << 24);
}

static inline void write_u64_le(uint8_t *dst, uint64_t value)
{
    for (size_t i = 0; i < 8; ++i) {
        dst[i] = (uint8_t)((value >> (8u * i)) & 0xFFu);
    }
}

static inline uint64_t read_u64_le(const uint8_t *src)
{
    uint64_t value = 0;
    for (size_t i = 0; i < 8; ++i) {
        value |= ((uint64_t)src[i] << (8u * i));
    }
    return value;
}

void packets_payload_sync_init(packets_payload_sync_t *payload)
{
    if (payload == NULL) {
        return;
    }

    memset(payload, 0, sizeof(*payload));
    payload->version = PACKETS_PAYLOAD_SYNC_VERSION;
}

esp_err_t packets_payload_sync_encode(const packets_payload_sync_t *payload,
                                      uint8_t *buffer,
                                      size_t buffer_length,
                                      size_t *used_bytes)
{
    if (payload == NULL || buffer == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (buffer_length < PACKETS_PAYLOAD_SYNC_ENCODED_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }

    if (payload->version != PACKETS_PAYLOAD_SYNC_VERSION) {
        return ESP_ERR_INVALID_VERSION;
    }

    memset(buffer, 0, PACKETS_PAYLOAD_SYNC_ENCODED_SIZE);

    size_t offset = 0;
    buffer[offset++] = payload->version;
    write_u16_le(&buffer[offset], payload->node_id);
    offset += 2;
    write_u16_le(&buffer[offset], payload->status_flags);
    offset += 2;
    write_u16_le(&buffer[offset], payload->battery_mv);
    offset += 2;
    write_u32_le(&buffer[offset], payload->uptime_s);
    offset += 4;
    write_u32_le(&buffer[offset], (uint32_t)payload->latitude_e7);
    offset += 4;
    write_u32_le(&buffer[offset], (uint32_t)payload->longitude_e7);
    offset += 4;
    write_u32_le(&buffer[offset], (uint32_t)payload->altitude_mm);
    offset += 4;
    write_u16_le(&buffer[offset], payload->speed_centi_knots);
    offset += 2;
    write_u16_le(&buffer[offset], payload->course_centi_deg);
    offset += 2;
    buffer[offset++] = payload->satellites_used;
    buffer[offset++] = payload->fix_quality;
    write_u64_le(&buffer[offset], payload->last_fix_ms);
    offset += 8;

    if (used_bytes != NULL) {
        *used_bytes = offset;
    }

    return ESP_OK;
}

esp_err_t packets_payload_sync_decode(packets_payload_sync_t *payload,
                                      const uint8_t *buffer,
                                      size_t buffer_length)
{
    if (payload == NULL || buffer == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (buffer_length != PACKETS_PAYLOAD_SYNC_ENCODED_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }

    packets_payload_sync_init(payload);

    size_t offset = 0;
    payload->version = buffer[offset++];
    if (payload->version != PACKETS_PAYLOAD_SYNC_VERSION) {
        return ESP_ERR_INVALID_VERSION;
    }

    payload->node_id = read_u16_le(&buffer[offset]);
    offset += 2;
    payload->status_flags = read_u16_le(&buffer[offset]);
    offset += 2;
    payload->battery_mv = read_u16_le(&buffer[offset]);
    offset += 2;
    payload->uptime_s = read_u32_le(&buffer[offset]);
    offset += 4;
    payload->latitude_e7 = (int32_t)read_u32_le(&buffer[offset]);
    offset += 4;
    payload->longitude_e7 = (int32_t)read_u32_le(&buffer[offset]);
    offset += 4;
    payload->altitude_mm = (int32_t)read_u32_le(&buffer[offset]);
    offset += 4;
    payload->speed_centi_knots = read_u16_le(&buffer[offset]);
    offset += 2;
    payload->course_centi_deg = read_u16_le(&buffer[offset]);
    offset += 2;
    payload->satellites_used = buffer[offset++];
    payload->fix_quality = buffer[offset++];
    payload->last_fix_ms = read_u64_le(&buffer[offset]);

    return ESP_OK;
}
