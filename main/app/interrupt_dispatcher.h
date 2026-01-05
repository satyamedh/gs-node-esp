#pragma once

#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    INTERRUPT_CHANNEL_BQ25798 = 0,
    INTERRUPT_CHANNEL_ADS1115,
    INTERRUPT_CHANNEL_MCP23017_PORTB,
    INTERRUPT_CHANNEL_MCP23017_PORTA,
    INTERRUPT_CHANNEL_SX126X_DIO1,
    INTERRUPT_CHANNEL_COUNT
} interrupt_channel_t;

esp_err_t interrupt_dispatcher_init(void);
esp_err_t interrupt_dispatcher_deinit(void);

esp_err_t interrupt_dispatcher_send_mesh_frame(const uint8_t *frame, size_t frame_len);
uint16_t interrupt_dispatcher_next_pkt_id(void);
esp_err_t interrupt_dispatcher_request_listen(void);

typedef struct {
    uint16_t pkt_id;
    uint16_t src_node_id;
    uint16_t dst_node_id;
    uint8_t pkt_type;
    uint8_t base_type;
    uint8_t flags;
    uint8_t hop_limit;
    uint8_t payload_len;
    int16_t rssi_dbm;
    int16_t snr_db;
    int16_t signal_rssi_dbm;
    uint64_t timestamp_ms;
} interrupt_dispatcher_ack_info_t;

typedef void (*interrupt_dispatcher_ack_observer_t)(const interrupt_dispatcher_ack_info_t *info, void *ctx);

esp_err_t interrupt_dispatcher_register_ack_observer(interrupt_dispatcher_ack_observer_t observer, void *ctx);

#ifdef __cplusplus
}
#endif
