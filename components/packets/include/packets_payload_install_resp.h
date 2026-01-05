#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PACKETS_PAYLOAD_INSTALL_RESP_VERSION (1u)
#define PACKETS_PAYLOAD_INSTALL_RESP_ENCODED_SIZE (3u)

typedef struct {
    uint8_t version;
    uint16_t responder_node_id;
} packets_payload_install_resp_t;

void packets_payload_install_resp_init(packets_payload_install_resp_t *payload);

esp_err_t packets_payload_install_resp_encode(const packets_payload_install_resp_t *payload,
                                              uint8_t *buffer,
                                              size_t buffer_length,
                                              size_t *used_bytes);

esp_err_t packets_payload_install_resp_decode(packets_payload_install_resp_t *payload,
                                              const uint8_t *buffer,
                                              size_t buffer_length);

#ifdef __cplusplus
}
#endif
