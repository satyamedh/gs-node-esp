#include <stdio.h>

#include "app_devices.h"
#include "app_peripherals.h"
#include "app_self_test.h"
#include "battery_monitor.h"
#include "test_mode.h"

#include "app_littlefs.h"
#include "bq25798.h"
#include "esp_err.h"
#include "esp_log.h"
#include "mesh_packet.h"
#include "packets_payload_sensor_data.h"
#include "sdkconfig.h"

static const char *TAG = "app_main";

static void log_sample_mesh_packet_bytes(const uint8_t *payload,
                                         size_t payload_len,
                                         uint16_t src_node_id,
                                         uint16_t dst_node_id)
{
    if (payload == NULL) {
        return;
    }

    if (payload_len > MESH_PKT_MAX_PAYLOAD_LEN) {
        ESP_LOGW(TAG, "Sample payload too large for mesh packet (%u bytes)", (unsigned)payload_len);
        return;
    }

    mesh_pkt_header_t header = {
        .signature = {(uint8_t)MESH_PKT_SIGNATURE0, (uint8_t)MESH_PKT_SIGNATURE1},
        .protocol_version = 1,
        .pkt_type = MESH_PKT_TYPE_DATA,
        .pkt_id = 0x4242,
        .src_node_id = src_node_id,
    .dst_node_id = dst_node_id,
        .hop_limit = 5,
        .flags = MESH_PKT_FLAG_RELIABLE,
        .payload_len = (uint8_t)payload_len,
        .reserved = 0,
    };

    uint8_t frame[MESH_PKT_MAX_FRAME_SIZE] = {0};
    size_t frame_len = 0;
    esp_err_t err = mesh_packet_encode(&header, payload, payload_len, frame, sizeof(frame), &frame_len);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Mesh packet encode failed: %s", esp_err_to_name(err));
        return;
    }

    char literal[(MESH_PKT_MAX_FRAME_SIZE * 5) + 1];
    size_t pos = 0;
    for (size_t i = 0; i < frame_len && pos < sizeof(literal); ++i) {
        int written = snprintf(&literal[pos], sizeof(literal) - pos, "0x%02X%s", frame[i],
                               (i + 1u < frame_len) ? ", " : "");
        if (written < 0 || (size_t)written >= sizeof(literal) - pos) {
            pos = sizeof(literal) - 1u;
            break;
        }
        pos += (size_t)written;
    }
    literal[pos] = '\0';
    ESP_LOGI(TAG,
             "Sample mesh packet bytes src=0x%04X dst=0x%04X (%u): {%s}",
             (unsigned)src_node_id,
             (unsigned)dst_node_id,
             (unsigned)frame_len,
             literal);
}

static void run_packets_payload_smoke_test(app_device_handles_t *handles)
{
    if (handles == NULL) {
        return;
    }

    packets_payload_sensor_data_t payload;
    packets_payload_sensor_data_init(&payload);

    esp_err_t err = packets_payload_sensor_data_collect(handles, &payload);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Sensor payload collect failed: %s", esp_err_to_name(err));
        return;
    }

    uint8_t buffer[256] = {0};
    size_t used = 0;
    err = packets_payload_sensor_data_serialize(&payload, buffer, sizeof(buffer), &used);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Sensor payload serialise failed: %s", esp_err_to_name(err));
        return;
    }

    packets_payload_sensor_data_t decoded;
    packets_payload_sensor_data_init(&decoded);
    err = packets_payload_sensor_data_deserialize(&decoded, buffer, used);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Sensor payload deserialise failed: %s", esp_err_to_name(err));
        return;
    }

    log_sample_mesh_packet_bytes(buffer, used, 0x0042u, (uint16_t)CONFIG_GS_NODE_ID);
    ESP_LOGI(TAG, "Sensor payload smoke test passed (%u bytes)", (unsigned)used);
}

void app_main(void)
{
    app_device_handles_t *handles = app_device_handles_get();
    app_device_handles_clear(handles);

    esp_err_t err = app_peripherals_init(handles);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Peripheral init failed: %s", esp_err_to_name(err));
        return;
    }

    err = app_self_test_run(handles);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Self-test encountered issues: %s", esp_err_to_name(err));
    }
    app_self_test_log_summary();

    uint32_t watchdog_period_ms = bq25798_get_watchdog_period_ms();
    if (watchdog_period_ms == 0) {
        ESP_LOGW(TAG, "BQ25798 watchdog disabled; staying on HP core");
    } else {
        ESP_LOGI(TAG, "BQ25798 watchdog period: %lu ms (handled on HP core)",
                 (unsigned long)watchdog_period_ms);
    }

    err = battery_monitor_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Battery monitor start failed: %s", esp_err_to_name(err));
    }

#if CONFIG_GS_TEST_MODE_ENABLE
    err = test_mode_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Radio test mode start failed: %s", esp_err_to_name(err));
    }
#endif

    run_packets_payload_smoke_test(handles);
}
