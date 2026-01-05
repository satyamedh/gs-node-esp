#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PACKETS_PAYLOAD_SYNC_VERSION (1u)
#define PACKETS_PAYLOAD_SYNC_ENCODED_SIZE (37u)

enum {
    PACKETS_PAYLOAD_SYNC_STATUS_GPS_LOCK        = 1u << 0,
    PACKETS_PAYLOAD_SYNC_STATUS_EXTERNAL_POWER  = 1u << 1,
    PACKETS_PAYLOAD_SYNC_STATUS_SELF_TEST_OK    = 1u << 2,
    PACKETS_PAYLOAD_SYNC_STATUS_STORAGE_MOUNTED = 1u << 3,
};

typedef struct {
    uint8_t version;
    uint16_t node_id;
    uint16_t status_flags;
    uint16_t battery_mv;
    uint32_t uptime_s;
    int32_t latitude_e7;
    int32_t longitude_e7;
    int32_t altitude_mm;
    uint16_t speed_centi_knots;
    uint16_t course_centi_deg;
    uint8_t satellites_used;
    uint8_t fix_quality;
    uint64_t last_fix_ms;
} packets_payload_sync_t;

void packets_payload_sync_init(packets_payload_sync_t *payload);

esp_err_t packets_payload_sync_encode(const packets_payload_sync_t *payload,
                                      uint8_t *buffer,
                                      size_t buffer_length,
                                      size_t *used_bytes);

esp_err_t packets_payload_sync_decode(packets_payload_sync_t *payload,
                                      const uint8_t *buffer,
                                      size_t buffer_length);

#ifdef __cplusplus
}
#endif
