#include "packets_payload_install.h"

#include <string.h>

void packets_payload_install_init(packets_payload_install_t *payload)
{
    if (payload == NULL) {
        return;
    }

    memset(payload, 0, sizeof(*payload));
    payload->version = PACKETS_PAYLOAD_INSTALL_VERSION;
}

esp_err_t packets_payload_install_encode(const packets_payload_install_t *payload,
                                         uint8_t *buffer,
                                         size_t buffer_length,
                                         size_t *used_bytes)
{
    if ((payload == NULL) || (buffer == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (payload->version != PACKETS_PAYLOAD_INSTALL_VERSION) {
        return ESP_ERR_INVALID_VERSION;
    }

    if (buffer_length != PACKETS_PAYLOAD_INSTALL_ENCODED_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }

    memset(buffer, 0, PACKETS_PAYLOAD_INSTALL_ENCODED_SIZE);

    size_t offset = 0;
    buffer[offset++] = payload->version;
    buffer[offset++] = (uint8_t)(payload->node_id & 0xFFu);
    buffer[offset++] = (uint8_t)((payload->node_id >> 8) & 0xFFu);

    const int32_t fields[] = {
        payload->latitude_e7,
        payload->longitude_e7,
        payload->altitude_mm,
    };

    for (size_t idx = 0; idx < (sizeof(fields) / sizeof(fields[0])); ++idx) {
        const int32_t value = fields[idx];
        buffer[offset++] = (uint8_t)(value & 0xFF);
        buffer[offset++] = (uint8_t)((value >> 8) & 0xFF);
        buffer[offset++] = (uint8_t)((value >> 16) & 0xFF);
        buffer[offset++] = (uint8_t)((value >> 24) & 0xFF);
    }

    if (used_bytes != NULL) {
        *used_bytes = PACKETS_PAYLOAD_INSTALL_ENCODED_SIZE;
    }

    return ESP_OK;
}

esp_err_t packets_payload_install_decode(packets_payload_install_t *payload,
                                         const uint8_t *buffer,
                                         size_t buffer_length)
{
    if ((payload == NULL) || (buffer == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (buffer_length != PACKETS_PAYLOAD_INSTALL_ENCODED_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }

    packets_payload_install_init(payload);

    size_t offset = 0;
    payload->version = buffer[offset++];
    payload->node_id = (uint16_t)buffer[offset] | (uint16_t)(buffer[offset + 1] << 8);
    offset += 2;

    if (payload->version != PACKETS_PAYLOAD_INSTALL_VERSION) {
        return ESP_ERR_INVALID_VERSION;
    }

    int32_t *fields[] = {
        &payload->latitude_e7,
        &payload->longitude_e7,
        &payload->altitude_mm,
    };

    for (size_t idx = 0; idx < (sizeof(fields) / sizeof(fields[0])); ++idx) {
        int32_t value = 0;
    value |= (int32_t)buffer[offset++];
    value |= (int32_t)buffer[offset++] << 8;
    value |= (int32_t)buffer[offset++] << 16;
    value |= (int32_t)buffer[offset++] << 24;
        *fields[idx] = value;
    }

    return ESP_OK;
}
