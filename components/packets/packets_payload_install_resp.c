#include "packets_payload_install_resp.h"

#include <string.h>

void packets_payload_install_resp_init(packets_payload_install_resp_t *payload)
{
    if (payload == NULL) {
        return;
    }

    memset(payload, 0, sizeof(*payload));
    payload->version = PACKETS_PAYLOAD_INSTALL_RESP_VERSION;
}

esp_err_t packets_payload_install_resp_encode(const packets_payload_install_resp_t *payload,
                                              uint8_t *buffer,
                                              size_t buffer_length,
                                              size_t *used_bytes)
{
    if ((payload == NULL) || (buffer == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (payload->version != PACKETS_PAYLOAD_INSTALL_RESP_VERSION) {
        return ESP_ERR_INVALID_VERSION;
    }

    if (buffer_length != PACKETS_PAYLOAD_INSTALL_RESP_ENCODED_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }

    buffer[0] = payload->version;
    buffer[1] = (uint8_t)(payload->responder_node_id & 0xFFu);
    buffer[2] = (uint8_t)((payload->responder_node_id >> 8) & 0xFFu);

    if (used_bytes != NULL) {
        *used_bytes = PACKETS_PAYLOAD_INSTALL_RESP_ENCODED_SIZE;
    }

    return ESP_OK;
}

esp_err_t packets_payload_install_resp_decode(packets_payload_install_resp_t *payload,
                                              const uint8_t *buffer,
                                              size_t buffer_length)
{
    if ((payload == NULL) || (buffer == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (buffer_length < PACKETS_PAYLOAD_INSTALL_RESP_ENCODED_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }

    packets_payload_install_resp_init(payload);

    payload->version = buffer[0];
    payload->responder_node_id = (uint16_t)buffer[1] | (uint16_t)(buffer[2] << 8);

    if (payload->version != PACKETS_PAYLOAD_INSTALL_RESP_VERSION) {
        return ESP_ERR_INVALID_VERSION;
    }

    return ESP_OK;
}
