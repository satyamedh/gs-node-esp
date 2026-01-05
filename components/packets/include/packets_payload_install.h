#pragma once

#include <stdint.h>
#include <stddef.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PACKETS_PAYLOAD_INSTALL_VERSION (1u)
#define PACKETS_PAYLOAD_INSTALL_ENCODED_SIZE (15u)

typedef struct {
    uint8_t version;
    uint16_t node_id;
    int32_t latitude_e7;
    int32_t longitude_e7;
    int32_t altitude_mm;
} packets_payload_install_t;

void packets_payload_install_init(packets_payload_install_t *payload);

esp_err_t packets_payload_install_encode(const packets_payload_install_t *payload,
                                         uint8_t *buffer,
                                         size_t buffer_length,
                                         size_t *used_bytes);

esp_err_t packets_payload_install_decode(packets_payload_install_t *payload,
                                         const uint8_t *buffer,
                                         size_t buffer_length);

#ifdef __cplusplus
}
#endif
