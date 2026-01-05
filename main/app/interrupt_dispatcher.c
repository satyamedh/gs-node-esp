#include "sx126x.h"
#include "sx126x_hal_esp32.h"
#include "interrupt_dispatcher.h"
#include "sx126x_driver_version.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "app_devices.h"
#include "bq25798.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_err.h"
#include "mcp23017.h"
#include "mesh_packet.h"
#include "node_sync_store.h"
#include "node_distance_map.h"
#include "packets_payload_sensor_data.h"
#include "packets_payload_sync.h"
#include "packets_payload_install.h"
#include "packets_payload_install_resp.h"
#include "app_nvs.h"
#include "sdkconfig.h"
#ifndef CONFIG_LOG_MAXIMUM_LEVEL
#define CONFIG_LOG_MAXIMUM_LEVEL 5
#endif
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define INTERRUPT_ISR_FLAGS (ESP_INTR_FLAG_IRAM)
#define SX126X_DEFAULT_RF_FREQ_HZ 867000000UL
#define SX126X_DEFAULT_SYNC_WORD 0x12
#define SX126X_TX_BASE_ADDRESS 0x00
#define SX126X_RX_BASE_ADDRESS 0x80
#define SX126X_REG_VERSION_ADDR 0x0918
#define SX126X_CAL_IMG_FREQ_MIN_MHZ 865U
#define SX126X_CAL_IMG_FREQ_MAX_MHZ 868U

typedef struct {
    interrupt_channel_t channel;
    gpio_num_t gpio;
    const char *label;
} interrupt_source_t;

static const char *TAG = "interrupt_dispatcher";
DRAM_ATTR static const char s_interrupt_log_fmt[] = "[INT] %s\n";

static const interrupt_source_t s_sources[] = {
    { INTERRUPT_CHANNEL_BQ25798, GPIO_NUM_1, "BQ25798" },
    { INTERRUPT_CHANNEL_ADS1115, GPIO_NUM_2, "ADS1115" },
    { INTERRUPT_CHANNEL_MCP23017_PORTB, GPIO_NUM_4, "MCP23017_B" },
    { INTERRUPT_CHANNEL_MCP23017_PORTA, GPIO_NUM_5, "MCP23017_A" },
    { INTERRUPT_CHANNEL_SX126X_DIO1, GPIO_NUM_0, "SX126X_DIO1" },
};

typedef char interrupt_source_table_mismatch[(INTERRUPT_CHANNEL_COUNT == (sizeof(s_sources) / sizeof(s_sources[0]))) ? 1 : -1];

typedef struct {
    interrupt_channel_t channel;
} interrupt_event_t;

typedef struct {
    uint16_t mask;
    const char *label;
} mcp23017_porta_pin_t;

static const mcp23017_porta_pin_t s_mcp23017_porta_pins[] = {
    { MCP23017_PIN_GPA(0), "REQ_MANUAL_MEASUREMENT_BTN" },
    { MCP23017_PIN_GPA(1), "REQ_PROVISIONING_BTN" },
    { MCP23017_PIN_GPA(2), "REQ_SAFE_REBOOT_BTN" },
    { MCP23017_PIN_GPA(3), "REQ_SYNC_NODE_BTN" },
    { MCP23017_PIN_GPA(4), "DS3231_INT" },
};

typedef struct {
    size_t offset;
    uint8_t mask;
    const char *prefix;
    const char *label;
} bq25798_flag_desc_t;

static const uint16_t MCP23017_PORTA_INTERRUPT_MASK =
    MCP23017_PIN_GPA(0) |
    MCP23017_PIN_GPA(1) |
    MCP23017_PIN_GPA(2) |
    MCP23017_PIN_GPA(3) |
    MCP23017_PIN_GPA(4);

static bool s_initialised = false;
static bool s_owns_isr_service = false;
static QueueHandle_t s_event_queue = NULL;
static TaskHandle_t s_worker_task = NULL;
static QueueHandle_t s_sx126x_rx_queue = NULL;
static TaskHandle_t s_sx126x_rx_task = NULL;
static QueueHandle_t s_sx126x_tx_queue = NULL;
static QueueHandle_t s_sx126x_tx_irq_queue = NULL;
static TaskHandle_t s_sx126x_tx_task = NULL;
static portMUX_TYPE s_pkt_id_spinlock = portMUX_INITIALIZER_UNLOCKED;
static uint16_t s_next_pkt_id = 1;
static portMUX_TYPE s_ack_observer_lock = portMUX_INITIALIZER_UNLOCKED;
static interrupt_dispatcher_ack_observer_t s_ack_observer = NULL;
static void *s_ack_observer_ctx = NULL;

static void interrupt_dispatcher_process_channel(interrupt_channel_t channel);
static void interrupt_dispatcher_process_mcp23017_porta(void);
static void interrupt_dispatcher_process_bq25798(void);
static void interrupt_dispatcher_process_sx126x_dio1(void);
static void interrupt_dispatcher_worker(void *arg);
static esp_err_t sx126x_expect_ok_tx(const char *action, sx126x_status_t status);
static void sx126x_rx_task(void *arg);
static esp_err_t sx126x_rx_pipeline_init(void);
static void sx126x_rx_pipeline_deinit(void);
static void sx126x_tx_task(void *arg);
static esp_err_t sx126x_tx_pipeline_init(void);
static void sx126x_tx_pipeline_deinit(void);
static esp_err_t sx126x_send_mesh_frame_now(const uint8_t *frame, size_t frame_len);
uint16_t interrupt_dispatcher_next_pkt_id(void);
static esp_err_t sx126x_configure_rx_mode(sx126x_hal_esp32_ctx_t *ctx);
static esp_err_t sx126x_force_listen(void);
static esp_err_t sx126x_resume_listen(void);

esp_err_t interrupt_dispatcher_send_mesh_frame(const uint8_t *frame, size_t frame_len);

static inline uint16_t get_self_node_id(void)
{
    return (uint16_t)CONFIG_GS_NODE_ID;
}

static double degrees_to_radians(double degrees)
{
    return degrees * (M_PI / 180.0);
}

static double planar_distance_m(double lat1_deg, double lon1_deg, double lat2_deg, double lon2_deg)
{
    const double avg_lat_rad = degrees_to_radians((lat1_deg + lat2_deg) / 2.0);
    const double delta_lon = lon2_deg - lon1_deg;
    const double delta_lat = lat2_deg - lat1_deg;

    const double delta_x_km = delta_lon * cos(avg_lat_rad) * 111.32;
    const double delta_y_km = delta_lat * 110.57;

    return sqrt((delta_x_km * delta_x_km) + (delta_y_km * delta_y_km)) * 1000.0;
}

static bool load_self_location(double *lat_deg, double *lon_deg)
{
    if (lat_deg == NULL || lon_deg == NULL) {
        return false;
    }

    app_nvs_location_t location = {0};
    bool has_location = false;
    if (app_nvs_load_location(&location, &has_location) != ESP_OK || !has_location) {
        return false;
    }

    *lat_deg = location.latitude_deg;
    *lon_deg = location.longitude_deg;
    return true;
}

typedef struct {
    const packets_payload_install_t *install_payload;
    double best_distance_m;
    uint16_t best_node_id;
} install_distance_ctx_t;

typedef struct {
    uint8_t payload_len;
    uint8_t copy_len;
    uint8_t buffer_offset;
    bool truncated;
    int16_t rssi_dbm;
    int16_t snr_db;
    int16_t signal_rssi_dbm;
    uint64_t rx_timestamp_ms;
    uint8_t payload[];
} sx126x_rx_event_t;

typedef struct {
    uint8_t frame_len;
    uint8_t frame[];
} sx126x_tx_item_t;

static bool install_distance_callback(const node_sync_store_entry_t *entry, void *ctx)
{
    install_distance_ctx_t *state = (install_distance_ctx_t *)ctx;
    if ((state == NULL) || (entry == NULL) || (state->install_payload == NULL)) {
        return false;
    }

    if (entry->payload.node_id == state->install_payload->node_id) {
        return true;
    }

    if (entry->payload.node_id == get_self_node_id()) {
        return true;
    }

    if ((entry->payload.latitude_e7 == 0) && (entry->payload.longitude_e7 == 0)) {
        return true;
    }

    const double candidate_distance = planar_distance_m(
        (double)state->install_payload->latitude_e7 / 1e7,
        (double)state->install_payload->longitude_e7 / 1e7,
        (double)entry->payload.latitude_e7 / 1e7,
        (double)entry->payload.longitude_e7 / 1e7);

    if (candidate_distance < state->best_distance_m) {
        state->best_distance_m = candidate_distance;
        state->best_node_id = entry->payload.node_id;
    }

    return true;
}

static esp_err_t handle_install_packet(const mesh_pkt_header_t *header,
                                       const packets_payload_install_t *install_payload)
{
    if ((header == NULL) || (install_payload == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (header->src_node_id == get_self_node_id()) {
        ESP_LOGD(TAG, "Ignoring INSTALL from self node 0x%04X", (unsigned)header->src_node_id);
        return ESP_OK;
    }

    if ((install_payload->latitude_e7 == 0) && (install_payload->longitude_e7 == 0)) {
        ESP_LOGW(TAG, "INSTALL payload missing location; skipping");
        return ESP_OK;
    }

    install_distance_ctx_t ctx = {
        .install_payload = install_payload,
        .best_distance_m = DBL_MAX,
        .best_node_id = 0,
    };

    esp_err_t iter_err = node_sync_store_iterate(install_distance_callback, &ctx);
    if (iter_err != ESP_OK) {
        ESP_LOGW(TAG, "INSTALL nearest search incomplete: %s", esp_err_to_name(iter_err));
    }

    double self_lat = 0.0;
    double self_lon = 0.0;
    const bool have_self_location = load_self_location(&self_lat, &self_lon);

    double self_distance_m = DBL_MAX;
    if (have_self_location) {
        self_distance_m = planar_distance_m(
            (double)install_payload->latitude_e7 / 1e7,
            (double)install_payload->longitude_e7 / 1e7,
            self_lat,
            self_lon);
    }

    ESP_LOGI(TAG,
             "INSTALL lookup: closest known=0x%04X dist=%.2fm self_dist=%.2fm",
             (unsigned)ctx.best_node_id,
             (ctx.best_distance_m == DBL_MAX) ? -1.0 : ctx.best_distance_m,
             self_distance_m);

    if (!have_self_location) {
        ESP_LOGW(TAG, "Cannot evaluate INSTALL response; self location unavailable");
        return ESP_OK;
    }

    if (self_distance_m >= ctx.best_distance_m) {
        ESP_LOGI(TAG, "Another node (0x%04X) is closer; not responding", (unsigned)ctx.best_node_id);
        return ESP_OK;
    }

    packets_payload_install_resp_t resp_payload;
    packets_payload_install_resp_init(&resp_payload);
    resp_payload.responder_node_id = get_self_node_id();

    uint8_t resp_buf[PACKETS_PAYLOAD_INSTALL_RESP_ENCODED_SIZE];
    size_t resp_len = 0;
    esp_err_t err = packets_payload_install_resp_encode(&resp_payload, resp_buf, sizeof(resp_buf), &resp_len);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to encode INSTALL_RESP payload: %s", esp_err_to_name(err));
        return err;
    }

    mesh_pkt_header_t resp_header = {0};
    resp_header.signature[0] = MESH_PKT_SIGNATURE0;
    resp_header.signature[1] = MESH_PKT_SIGNATURE1;
    resp_header.protocol_version = header->protocol_version;
    resp_header.pkt_type = mesh_pkt_type_make_ack(MESH_PKT_TYPE_INSTALL_RESP);
    resp_header.pkt_id = header->pkt_id;
    resp_header.frag_info = 0;
    resp_header.src_node_id = get_self_node_id();
    resp_header.dst_node_id = header->src_node_id;
    resp_header.hop_limit = 3;
    resp_header.flags = 0;
    resp_header.payload_len = (uint8_t)resp_len;
    resp_header.reserved = 0;

    uint8_t frame[MESH_PKT_HEADER_SIZE + PACKETS_PAYLOAD_INSTALL_RESP_ENCODED_SIZE];
    size_t written = 0;
    err = mesh_packet_encode(&resp_header, resp_buf, resp_len, frame, sizeof(frame), &written);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to encode INSTALL_RESP frame: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG,
             "Responding to INSTALL from 0x%04X with INSTALL_RESP ACK (len=%u)",
             (unsigned)header->src_node_id,
             (unsigned)written);

    err = interrupt_dispatcher_send_mesh_frame(frame, written);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "INSTALL_RESP send failed: %s", esp_err_to_name(err));
    }

    return err;
}

static esp_err_t sx126x_expect_ok_tx(const char *action, sx126x_status_t status)
{
    if (status == SX126X_STATUS_OK) {
        return ESP_OK;
    }

    ESP_LOGE(TAG, "SX126x %s failed (status=%d)", action, (int)status);
    return ESP_FAIL;
}

static esp_err_t sx126x_configure_rx_mode(sx126x_hal_esp32_ctx_t *ctx)
{
    if (ctx == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t first_error = ESP_OK;

    esp_err_t err = sx126x_expect_ok_tx("set_standby", sx126x_set_standby(ctx, SX126X_STANDBY_CFG_RC));
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    err = sx126x_expect_ok_tx("set_pkt_type", sx126x_set_pkt_type(ctx, SX126X_PKT_TYPE_LORA));
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    err = sx126x_expect_ok_tx("set_rf_freq", sx126x_set_rf_freq(ctx, SX126X_DEFAULT_RF_FREQ_HZ));
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    const sx126x_lora_sf_t sf = SX126X_LORA_SF11;
    const sx126x_lora_bw_t bw = SX126X_LORA_BW_125;
    const sx126x_lora_cr_t cr = SX126X_LORA_CR_4_5;

    const uint32_t bw_hz = sx126x_get_lora_bw_in_hz(bw);
    uint8_t ldro = 0U;
    if (bw_hz != 0U) {
        const uint32_t symbol_time_us = (1UL << sf) * 1000000UL / bw_hz;
        ldro = (symbol_time_us >= 16000UL) ? 1U : 0U;
    }

    const sx126x_mod_params_lora_t mod_params = {
        .sf = sf,
        .bw = bw,
        .cr = cr,
        .ldro = ldro,
    };

    err = sx126x_expect_ok_tx("set_lora_mod_params", sx126x_set_lora_mod_params(ctx, &mod_params));
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    err = sx126x_expect_ok_tx("set_lora_sync_word", sx126x_set_lora_sync_word(ctx, SX126X_DEFAULT_SYNC_WORD));
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    err = sx126x_expect_ok_tx("set_buffer_base_address", sx126x_set_buffer_base_address(ctx, SX126X_TX_BASE_ADDRESS, SX126X_RX_BASE_ADDRESS));
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    esp_err_t clear_all_err = sx126x_expect_ok_tx("clear_irq_status", sx126x_clear_irq_status(ctx, SX126X_IRQ_ALL));
    if (clear_all_err != ESP_OK) {
        first_error = clear_all_err;
    }

    const sx126x_status_t restore_dio = sx126x_set_dio_irq_params(ctx,
                                                                  SX126X_IRQ_RX_DONE,
                                                                  SX126X_IRQ_RX_DONE,
                                                                  SX126X_IRQ_NONE,
                                                                  SX126X_IRQ_NONE);
    if (restore_dio != SX126X_STATUS_OK) {
        ESP_LOGW(TAG, "Failed to restore RX DIO mapping (status=%d)", (int)restore_dio);
        if (first_error == ESP_OK) {
            first_error = ESP_FAIL;
        }
    }

    const sx126x_pkt_params_lora_t rx_pkt_params = {
        .preamble_len_in_symb = 12,
        .header_type = SX126X_LORA_PKT_EXPLICIT,
        .pld_len_in_bytes = 255,
        .crc_is_on = true,
        .invert_iq_is_on = false,
    };

    esp_err_t rx_params_err = sx126x_expect_ok_tx("set_lora_pkt_params", sx126x_set_lora_pkt_params(ctx, &rx_pkt_params));
    if ((rx_params_err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = rx_params_err;
    }

    esp_err_t rxe_err = sx126x_hal_esp32_set_rxe(ctx, true);
    if ((rxe_err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = rxe_err;
    }

    const sx126x_status_t rx_status = sx126x_set_rx_with_timeout_in_rtc_step(ctx, SX126X_RX_CONTINUOUS);
    if (rx_status != SX126X_STATUS_OK) {
        ESP_LOGE(TAG, "Failed to restart SX126x RX (status=%d)", (int)rx_status);
        if (first_error == ESP_OK) {
            first_error = ESP_FAIL;
        }
    }

    return first_error;
}

static esp_err_t sx126x_force_listen(void)
{
    app_device_handles_t *handles = app_device_handles_get();
    if ((handles == NULL) || (handles->sx126x_hal_ctx == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }

    sx126x_hal_esp32_ctx_t *ctx = handles->sx126x_hal_ctx;

    (void)sx126x_hal_esp32_set_rxe(ctx, false);

    esp_err_t first_error = ESP_OK;

    esp_err_t err = sx126x_expect_ok_tx("reset", sx126x_reset(ctx));
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    err = sx126x_expect_ok_tx("wakeup", sx126x_wakeup(ctx));
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    err = sx126x_expect_ok_tx("set_reg_mode", sx126x_set_reg_mode(ctx, SX126X_REG_MODE_DCDC));
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    err = sx126x_expect_ok_tx("clear_device_errors", sx126x_clear_device_errors(ctx));
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    err = sx126x_expect_ok_tx("set_standby_xosc", sx126x_set_standby(ctx, SX126X_STANDBY_CFG_XOSC));
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    err = sx126x_expect_ok_tx("set_dio2_rf_switch_ctrl", sx126x_set_dio2_as_rf_sw_ctrl(ctx, true));
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    err = sx126x_expect_ok_tx("calibrate_all", sx126x_cal(ctx, SX126X_CAL_ALL));
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    err = sx126x_expect_ok_tx("calibrate_image", sx126x_cal_img_in_mhz(ctx, SX126X_CAL_IMG_FREQ_MIN_MHZ, SX126X_CAL_IMG_FREQ_MAX_MHZ));
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    err = sx126x_expect_ok_tx("clear_device_errors", sx126x_clear_device_errors(ctx));
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    err = sx126x_expect_ok_tx("set_rx_tx_fallback_mode", sx126x_set_rx_tx_fallback_mode(ctx, SX126X_FALLBACK_STDBY_RC));
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    uint8_t silicon_version = 0;
    const sx126x_status_t version_status = sx126x_read_register(ctx, SX126X_REG_VERSION_ADDR, &silicon_version, 1);
    if (version_status == SX126X_STATUS_OK) {
        ESP_LOGI(TAG,
                 "SX126x silicon version 0x%02X (driver %s)",
                 (unsigned)silicon_version,
                 sx126x_driver_version_get_version_string());
    } else {
        ESP_LOGW(TAG, "Failed to read SX126x silicon version (status=%d)", (int)version_status);
    }

    err = sx126x_configure_rx_mode(ctx);
    if ((err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = err;
    }

    if (first_error == ESP_OK) {
        ESP_LOGI(TAG, "SX126x forced into RX listen mode");
    } else {
        ESP_LOGW(TAG, "SX126x force listen encountered error: %s", esp_err_to_name(first_error));
    }

    return first_error;
}

static esp_err_t sx126x_resume_listen(void)
{
    app_device_handles_t *handles = app_device_handles_get();
    if ((handles == NULL) || (handles->sx126x_hal_ctx == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }

    return sx126x_configure_rx_mode(handles->sx126x_hal_ctx);
}

static esp_err_t sx126x_send_mesh_frame_now(const uint8_t *frame, size_t frame_len)
{
    if ((frame == NULL) || (frame_len == 0U)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (frame_len > 255U) {
        return ESP_ERR_INVALID_SIZE;
    }

    app_device_handles_t *handles = app_device_handles_get();
    if ((handles == NULL) || (handles->sx126x_hal_ctx == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }

    if (s_sx126x_tx_irq_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    sx126x_hal_esp32_ctx_t *ctx = handles->sx126x_hal_ctx;

    esp_err_t err = sx126x_hal_esp32_set_rxe(ctx, false);
    if (err != ESP_OK) {
        return err;
    }

    (void)xQueueReset(s_sx126x_tx_irq_queue);

    esp_err_t first_error = ESP_OK;

    do {
        err = sx126x_expect_ok_tx("set_standby", sx126x_set_standby(ctx, SX126X_STANDBY_CFG_RC));
        if (err != ESP_OK) {
            first_error = err;
            break;
        }

        err = sx126x_expect_ok_tx("set_pkt_type", sx126x_set_pkt_type(ctx, SX126X_PKT_TYPE_LORA));
        if (err != ESP_OK) {
            first_error = err;
            break;
        }

        err = sx126x_expect_ok_tx("clear_irq_status", sx126x_clear_irq_status(ctx, SX126X_IRQ_ALL));
        if (err != ESP_OK) {
            first_error = err;
            break;
        }

        err = sx126x_expect_ok_tx("set_dio_irq_params",
                                   sx126x_set_dio_irq_params(ctx,
                                                             (sx126x_irq_mask_t)(SX126X_IRQ_TX_DONE | SX126X_IRQ_TIMEOUT),
                                                             (sx126x_irq_mask_t)(SX126X_IRQ_TX_DONE | SX126X_IRQ_TIMEOUT),
                                                             SX126X_IRQ_NONE,
                                                             SX126X_IRQ_NONE));
        if (err != ESP_OK) {
            first_error = err;
            break;
        }

        const sx126x_pkt_params_lora_t pkt_params = {
            .preamble_len_in_symb = 12,
            .header_type = SX126X_LORA_PKT_EXPLICIT,
            .pld_len_in_bytes = (uint8_t)frame_len,
            .crc_is_on = true,
            .invert_iq_is_on = false,
        };

        err = sx126x_expect_ok_tx("set_lora_pkt_params", sx126x_set_lora_pkt_params(ctx, &pkt_params));
        if (err != ESP_OK) {
            first_error = err;
            break;
        }

        err = sx126x_expect_ok_tx("write_buffer", sx126x_write_buffer(ctx, 0x00, frame, (uint8_t)frame_len));
        if (err != ESP_OK) {
            first_error = err;
            break;
        }

        const sx126x_pa_cfg_params_t pa_cfg = {
            .pa_duty_cycle = 0x04,
            .hp_max = 0x07,
            .device_sel = 0x01,
            .pa_lut = 0x01,
        };

        err = sx126x_expect_ok_tx("set_pa_cfg", sx126x_set_pa_cfg(ctx, &pa_cfg));
        if (err != ESP_OK) {
            first_error = err;
            break;
        }

    err = sx126x_expect_ok_tx("set_tx_params", sx126x_set_tx_params(ctx, (int8_t)14, SX126X_RAMP_200_US));
        if (err != ESP_OK) {
            first_error = err;
            break;
        }

        const uint32_t timeout_steps = sx126x_convert_timeout_in_ms_to_rtc_step(5000UL);
        err = sx126x_expect_ok_tx("set_tx", sx126x_set_tx_with_timeout_in_rtc_step(ctx, timeout_steps));
        if (err != ESP_OK) {
            first_error = err;
            break;
        }

        const TickType_t wait_ticks = pdMS_TO_TICKS(5000UL + 100UL);
        sx126x_irq_mask_t irq_mask = SX126X_IRQ_NONE;
        bool tx_done = false;
        bool tx_timeout = false;

        if (xQueueReceive(s_sx126x_tx_irq_queue, &irq_mask, wait_ticks) == pdTRUE) {
            if ((irq_mask & SX126X_IRQ_TX_DONE) != 0U) {
                tx_done = true;
            }
            if ((irq_mask & SX126X_IRQ_TIMEOUT) != 0U) {
                tx_timeout = true;
            }

            const sx126x_irq_mask_t unexpected = (sx126x_irq_mask_t)(irq_mask & (sx126x_irq_mask_t)~(SX126X_IRQ_TX_DONE | SX126X_IRQ_TIMEOUT));
            if (unexpected != SX126X_IRQ_NONE) {
                ESP_LOGW(TAG, "Unexpected IRQ mask bits after TX: 0x%04X", (unsigned)unexpected);
            }
        } else {
            ESP_LOGW(TAG, "Timed out waiting for SX126x TX IRQ");
        }

        if (!tx_done) {
            if (tx_timeout) {
                ESP_LOGW(TAG, "SX126x TX reported timeout");
                first_error = ESP_ERR_TIMEOUT;
            } else {
                ESP_LOGW(TAG, "SX126x TX timed out waiting for completion");
                first_error = ESP_ERR_TIMEOUT;
            }
        }

    } while (0);

    esp_err_t rx_restore_err = sx126x_configure_rx_mode(ctx);
    if ((rx_restore_err != ESP_OK) && (first_error == ESP_OK)) {
        first_error = rx_restore_err;
    }

    return first_error;
}

uint16_t interrupt_dispatcher_next_pkt_id(void)
{
    uint16_t next_id;
    portENTER_CRITICAL(&s_pkt_id_spinlock);
    next_id = s_next_pkt_id++;
    if (s_next_pkt_id == 0U) {
        s_next_pkt_id = 1U;
    }
    portEXIT_CRITICAL(&s_pkt_id_spinlock);
    return next_id;
}

esp_err_t interrupt_dispatcher_send_mesh_frame(const uint8_t *frame, size_t frame_len)
{
    if ((frame == NULL) || (frame_len == 0U)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (frame_len > 255U) {
        return ESP_ERR_INVALID_SIZE;
    }

    if ((s_sx126x_tx_queue == NULL) || !s_initialised) {
        return ESP_ERR_INVALID_STATE;
    }

    const size_t alloc_size = sizeof(sx126x_tx_item_t) + frame_len;
    sx126x_tx_item_t *item = (sx126x_tx_item_t *)heap_caps_malloc(alloc_size, MALLOC_CAP_8BIT);
    if (item == NULL) {
        ESP_LOGW(TAG, "Failed to allocate mesh TX item (len=%u)", (unsigned)frame_len);
        return ESP_ERR_NO_MEM;
    }

    item->frame_len = (uint8_t)frame_len;
    if (frame_len > 0U) {
        memcpy(item->frame, frame, frame_len);
    }

    sx126x_tx_item_t *item_ptr = item;
    if (xQueueSend(s_sx126x_tx_queue, &item_ptr, pdMS_TO_TICKS(500)) != pdTRUE) {
        ESP_LOGW(TAG, "Mesh TX queue full; dropping frame");
        heap_caps_free(item);
        return ESP_ERR_TIMEOUT;
    }

    ESP_LOGD(TAG, "Mesh TX enqueued (len=%u)", (unsigned)frame_len);
    return ESP_OK;
}

esp_err_t interrupt_dispatcher_request_listen(void)
{
    return sx126x_force_listen();
}

esp_err_t interrupt_dispatcher_register_ack_observer(interrupt_dispatcher_ack_observer_t observer, void *ctx)
{
    portENTER_CRITICAL(&s_ack_observer_lock);
    if ((s_ack_observer != NULL) && (observer != NULL)) {
        portEXIT_CRITICAL(&s_ack_observer_lock);
        return ESP_ERR_INVALID_STATE;
    }

    s_ack_observer = observer;
    s_ack_observer_ctx = (observer != NULL) ? ctx : NULL;
    portEXIT_CRITICAL(&s_ack_observer_lock);
    return ESP_OK;
}

static void log_sensor_payload_summary(const packets_payload_sensor_data_t *payload)
{
    if (payload == NULL) {
        return;
    }

    if (payload->has_rtc) {
        ESP_LOGI(TAG,
                 "Sensor RTC: %04u-%02u-%02u %02u:%02u:%02u (dow=%u)",
                 (unsigned)payload->rtc.year,
                 (unsigned)payload->rtc.month,
                 (unsigned)payload->rtc.day,
                 (unsigned)payload->rtc.hour,
                 (unsigned)payload->rtc.minute,
                 (unsigned)payload->rtc.second,
                 (unsigned)payload->rtc.day_of_week);
    }

    if (payload->has_environment) {
        const double temp_c = (double)payload->environment.temperature_c_centi / 100.0;
        const double humidity = (double)payload->environment.humidity_percent_centi / 100.0;
        ESP_LOGI(TAG,
                 "Sensor env: flags=0x%02X temp=%.2fC pressure=%luPa humidity=%.2f%%",
                 (unsigned)payload->environment.data_flags,
                 temp_c,
                 (unsigned long)payload->environment.pressure_pa,
                 humidity);
    }

    if (payload->has_light) {
        ESP_LOGI(TAG,
                 "Sensor light: flags=0x%02X raw=%u lux=%.3flx",
                 (unsigned)payload->light.data_flags,
                 (unsigned)payload->light.als_raw,
                 (double)payload->light.lux_milli / 1000.0);
    }

    if (payload->has_adc) {
        char buf[96];
        size_t pos = 0;
        for (uint8_t i = 0; i < payload->adc.channel_count && pos < sizeof(buf); ++i) {
            int written = snprintf(&buf[pos], sizeof(buf) - pos, "%sCh%u=%dmV",
                                   (i == 0) ? "" : ", ",
                                   (unsigned)i,
                                   (int)payload->adc.channel_millivolts[i]);
            if (written < 0) {
                break;
            }
            if ((size_t)written >= sizeof(buf) - pos) {
                pos = sizeof(buf) - 1u;
                break;
            }
            pos += (size_t)written;
        }
        buf[pos] = '\0';
        ESP_LOGI(TAG, "Sensor ADC: %s", buf);
    }

    if (payload->has_charger) {
        ESP_LOGI(TAG,
                 "Sensor charger: batt=%dmA in=%u mA vbus=%u mV vbat=%u mV vsys=%u mV flags=0x%02X",
                 (int)payload->charger.battery_current_ma,
                 (unsigned)payload->charger.input_current_ma,
                 (unsigned)payload->charger.vbus_mv,
                 (unsigned)payload->charger.vbat_mv,
                 (unsigned)payload->charger.vsys_mv,
                 (unsigned)payload->charger.status_flags);
    }

    if (payload->has_gps) {
        ESP_LOGI(TAG,
                 "Sensor GPS: flags=0x%02X lat=%.7f lon=%.7f alt=%.2fm speed=%.2fkt course=%.2fdeg sats=%u",
                 (unsigned)payload->gps.fix_flags,
                 (double)payload->gps.latitude_e7 / 1e7,
                 (double)payload->gps.longitude_e7 / 1e7,
                 (double)payload->gps.altitude_mm / 1000.0,
                 (double)payload->gps.speed_centi_knots / 100.0,
                 (double)payload->gps.course_centi_deg / 100.0,
                 (unsigned)payload->gps.satellites_used);
        ESP_LOGI(TAG,
                 "Sensor GPS timestamp: %04u-%02u-%02u %02u:%02u:%02u last_update=%llu ms",
                 (unsigned)payload->gps.timestamp_year,
                 (unsigned)payload->gps.timestamp_month,
                 (unsigned)payload->gps.timestamp_day,
                 (unsigned)payload->gps.timestamp_hour,
                 (unsigned)payload->gps.timestamp_minute,
                 (unsigned)payload->gps.timestamp_second,
                 (unsigned long long)payload->gps.last_update_ms);
    }

    if (payload->has_charger_flags) {
        ESP_LOGI(TAG,
                 "Sensor charger flags: C0=0x%02X C1=0x%02X C2=0x%02X C3=0x%02X F0=0x%02X F1=0x%02X",
                 (unsigned)payload->charger_flags.charger_flag0,
                 (unsigned)payload->charger_flags.charger_flag1,
                 (unsigned)payload->charger_flags.charger_flag2,
                 (unsigned)payload->charger_flags.charger_flag3,
                 (unsigned)payload->charger_flags.fault_flag0,
                 (unsigned)payload->charger_flags.fault_flag1);
    }

    if (payload->has_expander_snapshot) {
        ESP_LOGI(TAG,
                 "Sensor expander snapshot: flags=0x%04X captured=0x%04X",
                 (unsigned)payload->expander_snapshot.flags,
                 (unsigned)payload->expander_snapshot.captured);
    }
}

static void log_mesh_packet_frame(const uint8_t *frame,
                                  size_t frame_len,
                                  uint64_t rx_timestamp_ms,
                                  int16_t rssi_dbm,
                                  int16_t snr_db,
                                  int16_t signal_rssi_dbm)
{
    if (frame == NULL || frame_len == 0) {
        return;
    }

    mesh_pkt_header_t header = {0};
    const uint8_t *payload = NULL;
    size_t payload_len = 0;
    esp_err_t err = mesh_packet_decode(frame, frame_len, &header, &payload, &payload_len);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Mesh packet decode failed (%s, len=%u)", esp_err_to_name(err), (unsigned)frame_len);
        return;
    }

    const mesh_pkt_type_base_t base_type = mesh_pkt_type_base(header.pkt_type);
    const bool is_ack = mesh_pkt_type_is_ack(header.pkt_type);
    const bool is_nack = mesh_pkt_type_is_nack(header.pkt_type);

    ESP_LOGI(TAG,
             "Mesh packet header: src=0x%04X dst=0x%04X id=0x%04X type=0x%02X (base=0x%02X%s%s) flags=0x%02X hop=%u payload=%u rssi=%d snr=%d signal_rssi=%d ts=%llu",
             (unsigned)header.src_node_id,
             (unsigned)header.dst_node_id,
             (unsigned)header.pkt_id,
             (unsigned)header.pkt_type,
             (unsigned)base_type,
             is_ack ? " ACK" : "",
             (is_nack && !is_ack) ? " NACK" : "",
             (unsigned)header.flags,
             (unsigned)header.hop_limit,
             (unsigned)payload_len,
             (int)rssi_dbm,
             (int)snr_db,
             (int)signal_rssi_dbm,
             (unsigned long long)rx_timestamp_ms);

    if (is_ack) {
        interrupt_dispatcher_ack_observer_t observer = NULL;
        void *observer_ctx = NULL;

        portENTER_CRITICAL(&s_ack_observer_lock);
        observer = s_ack_observer;
        observer_ctx = s_ack_observer_ctx;
        portEXIT_CRITICAL(&s_ack_observer_lock);

        if (observer != NULL) {
            const interrupt_dispatcher_ack_info_t info = {
                .pkt_id = header.pkt_id,
                .src_node_id = header.src_node_id,
                .dst_node_id = header.dst_node_id,
                .pkt_type = header.pkt_type,
                .base_type = (uint8_t)base_type,
                .flags = header.flags,
                .hop_limit = header.hop_limit,
                .payload_len = (uint8_t)payload_len,
                .rssi_dbm = rssi_dbm,
                .snr_db = snr_db,
                .signal_rssi_dbm = signal_rssi_dbm,
                .timestamp_ms = rx_timestamp_ms,
            };
            observer(&info, observer_ctx);
        }
    }

    if (payload_len == 0) {
        return;
    }

    if (base_type == MESH_PKT_TYPE_DATA) {
        packets_payload_sensor_data_t decoded;
        esp_err_t payload_err = packets_payload_sensor_data_deserialize(&decoded, payload, payload_len);
        if (payload_err != ESP_OK) {
            ESP_LOGW(TAG, "Sensor payload decode failed: %s", esp_err_to_name(payload_err));
            return;
        }
        log_sensor_payload_summary(&decoded);

        const uint16_t self_node = get_self_node_id();
        const bool needs_ack = !is_ack && !is_nack &&
                               ((header.flags & MESH_PKT_FLAG_RELIABLE) != 0U) &&
                               (header.src_node_id != self_node) &&
                               (header.dst_node_id == self_node);

        if (needs_ack) {
            mesh_pkt_header_t ack_header = {0};
            ack_header.signature[0] = MESH_PKT_SIGNATURE0;
            ack_header.signature[1] = MESH_PKT_SIGNATURE1;
            ack_header.protocol_version = header.protocol_version;
            ack_header.pkt_type = mesh_pkt_type_make_ack(MESH_PKT_TYPE_DATA);
            ack_header.pkt_id = header.pkt_id;
            ack_header.frag_info = 0;
            ack_header.src_node_id = self_node;
            ack_header.dst_node_id = header.src_node_id;
            ack_header.hop_limit = 3;
            ack_header.flags = 0;
            ack_header.payload_len = 0;
            ack_header.reserved = 0;

            uint8_t ack_frame[MESH_PKT_HEADER_SIZE];
            size_t ack_written = 0;
            esp_err_t ack_err = mesh_packet_encode(&ack_header, NULL, 0, ack_frame, sizeof(ack_frame), &ack_written);
            if (ack_err != ESP_OK) {
                ESP_LOGW(TAG, "DATA ACK encode failed: %s", esp_err_to_name(ack_err));
            } else {
                ESP_LOGI(TAG,
                         "Sending DATA ACK to 0x%04X for pkt_id=0x%04X",
                         (unsigned)ack_header.dst_node_id,
                         (unsigned)ack_header.pkt_id);
                ack_err = interrupt_dispatcher_send_mesh_frame(ack_frame, ack_written);
                if (ack_err != ESP_OK) {
                    ESP_LOGW(TAG, "DATA ACK send failed: %s", esp_err_to_name(ack_err));
                }
            }
        }
    } else if (base_type == MESH_PKT_TYPE_SYNC) {
        packets_payload_sync_t sync = {0};
        esp_err_t payload_err = packets_payload_sync_decode(&sync, payload, payload_len);
        if (payload_err != ESP_OK) {
            ESP_LOGW(TAG, "Sync payload decode failed: %s", esp_err_to_name(payload_err));
            return;
        }
        ESP_LOGI(TAG,
                 "Sync payload: node=0x%04X status=0x%04X batt=%u mV uptime=%lus",
                 (unsigned)sync.node_id,
                 (unsigned)sync.status_flags,
                 (unsigned)sync.battery_mv,
                 (unsigned long)sync.uptime_s);
        ESP_LOGI(TAG,
                 "Sync location: lat=%.7f lon=%.7f alt=%.2fm speed=%.2fkt course=%.2fdeg sats=%u quality=%u last_fix=%llu ms",
                 (double)sync.latitude_e7 / 1e7,
                 (double)sync.longitude_e7 / 1e7,
                 (double)sync.altitude_mm / 1000.0,
                 (double)sync.speed_centi_knots / 100.0,
                 (double)sync.course_centi_deg / 100.0,
                 (unsigned)sync.satellites_used,
                 (unsigned)sync.fix_quality,
                 (unsigned long long)sync.last_fix_ms);

        bool replaced = false;
        node_sync_store_entry_t previous_entry = {0};
        esp_err_t store_err = node_sync_store_append(&sync, rx_timestamp_ms, &replaced, &previous_entry);
        if (store_err != ESP_OK) {
            ESP_LOGW(TAG, "Failed to persist SYNC record: %s", esp_err_to_name(store_err));
        } else {
            const node_sync_store_entry_t *prev_ptr = replaced ? &previous_entry : NULL;
            esp_err_t map_err = node_distance_map_maybe_update(&sync, prev_ptr);
            if (map_err != ESP_OK) {
                ESP_LOGW(TAG, "Distance map update failed: %s", esp_err_to_name(map_err));
            }
        }
    } else if (base_type == MESH_PKT_TYPE_INSTALL) {
        if (payload_len != PACKETS_PAYLOAD_INSTALL_ENCODED_SIZE) {
            ESP_LOGW(TAG, "INSTALL payload unexpected size %u", (unsigned)payload_len);
            return;
        }

        packets_payload_install_t install = {0};
        esp_err_t payload_err = packets_payload_install_decode(&install, payload, payload_len);
        if (payload_err != ESP_OK) {
            ESP_LOGW(TAG, "INSTALL payload decode failed: %s", esp_err_to_name(payload_err));
            return;
        }

        ESP_LOGI(TAG,
                 "INSTALL payload: node=0x%04X lat=%.7f lon=%.7f alt=%.2fm",
                 (unsigned)install.node_id,
                 (double)install.latitude_e7 / 1e7,
                 (double)install.longitude_e7 / 1e7,
                 (double)install.altitude_mm / 1000.0);

        (void)handle_install_packet(&header, &install);
    } else if (base_type == MESH_PKT_TYPE_INSTALL_RESP) {
        packets_payload_install_resp_t resp = {0};
        esp_err_t payload_err = packets_payload_install_resp_decode(&resp, payload, payload_len);
        if (payload_err != ESP_OK) {
            ESP_LOGW(TAG, "INSTALL_RESP decode failed: %s", esp_err_to_name(payload_err));
            return;
        }

        if (is_ack) {
            ESP_LOGI(TAG,
                     "INSTALL_RESP ACK from 0x%04X (responder=0x%04X)",
                     (unsigned)header.src_node_id,
                     (unsigned)resp.responder_node_id);
        } else if (is_nack) {
            ESP_LOGW(TAG,
                     "INSTALL_RESP NACK from 0x%04X (responder=0x%04X)",
                     (unsigned)header.src_node_id,
                     (unsigned)resp.responder_node_id);
        } else {
            ESP_LOGI(TAG,
                     "INSTALL_RESP from 0x%04X (responder=0x%04X)",
                     (unsigned)header.src_node_id,
                     (unsigned)resp.responder_node_id);
        }
    } else {
        ESP_LOGI(TAG, "Mesh payload type 0x%02X not parsed", (unsigned)header.pkt_type);
    }
}

static void IRAM_ATTR interrupt_dispatcher_log(const interrupt_source_t *source)
{
    if (source == NULL || source->label == NULL) {
        return;
    }

    esp_rom_printf(s_interrupt_log_fmt, source->label);
}

static void IRAM_ATTR interrupt_dispatcher_handle(const interrupt_source_t *source)
{
    if (source == NULL) {
        return;
    }

    interrupt_dispatcher_log(source);

    if (s_event_queue != NULL) {
        interrupt_event_t event = {
            .channel = source->channel,
        };
        BaseType_t higher_woken = pdFALSE;
        if (xQueueSendFromISR(s_event_queue, &event, &higher_woken) == pdPASS && higher_woken == pdTRUE) {
            portYIELD_FROM_ISR();
        }
    }
}

static void IRAM_ATTR interrupt_dispatcher_isr(void *arg)
{
    const interrupt_source_t *source = (const interrupt_source_t *)arg;
    interrupt_dispatcher_handle(source);
}

static const bq25798_flag_desc_t s_bq25798_flag_desc[] = {
    { offsetof(bq25798_interrupt_flags_t, charger_flag0), (uint8_t)(1u << 7), "C0", "IINDPMFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag0), (uint8_t)(1u << 6), "C0", "VINDPMFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag0), (uint8_t)(1u << 5), "C0", "WDFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag0), (uint8_t)(1u << 4), "C0", "POORSRCFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag0), (uint8_t)(1u << 3), "C0", "PGFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag0), (uint8_t)(1u << 2), "C0", "AC2PRESENTFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag0), (uint8_t)(1u << 1), "C0", "AC1PRESENTFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag0), (uint8_t)(1u << 0), "C0", "VBUSPRESENTFLAG" },

    { offsetof(bq25798_interrupt_flags_t, charger_flag1), (uint8_t)(1u << 7), "C1", "CHGFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag1), (uint8_t)BQ25798_CHARGER_FLAG1_ICO_DONE, "C1", "ICOFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag1), (uint8_t)(1u << 4), "C1", "VBUSFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag1), (uint8_t)(1u << 2), "C1", "TREGFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag1), (uint8_t)(1u << 1), "C1", "VBATPRESENTFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag1), (uint8_t)(1u << 0), "C1", "BC1.2DONEFLAG" },

    { offsetof(bq25798_interrupt_flags_t, charger_flag2), (uint8_t)(1u << 6), "C2", "DPDMDONEFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag2), (uint8_t)(1u << 5), "C2", "ADCDONEFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag2), (uint8_t)(1u << 4), "C2", "VSYSFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag2), (uint8_t)(1u << 3), "C2", "CHGTMRFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag2), (uint8_t)(1u << 2), "C2", "TRICHGTMRFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag2), (uint8_t)(1u << 1), "C2", "PRECHGTMRFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag2), (uint8_t)(1u << 0), "C2", "TOPOFFTMRFLAG" },

    { offsetof(bq25798_interrupt_flags_t, charger_flag3), (uint8_t)(1u << 4), "C3", "VBATOTGLOWFLAG" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag3), (uint8_t)(1u << 3), "C3", "TSCOLDMASK" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag3), (uint8_t)(1u << 2), "C3", "TSCOOLMASK" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag3), (uint8_t)(1u << 1), "C3", "TSWARMMASK" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag3), (uint8_t)(1u << 0), "C3", "TSHOTMASK" },

    { offsetof(bq25798_interrupt_flags_t, fault_flag0), (uint8_t)(1u << 7), "F0", "IBATREGSTAT" },
    { offsetof(bq25798_interrupt_flags_t, fault_flag0), (uint8_t)(1u << 6), "F0", "VBUSOVPSTAT" },
    { offsetof(bq25798_interrupt_flags_t, fault_flag0), (uint8_t)(1u << 5), "F0", "VBATOVPSTAT" },
    { offsetof(bq25798_interrupt_flags_t, fault_flag0), (uint8_t)(1u << 4), "F0", "IBUSOCPSTAT" },
    { offsetof(bq25798_interrupt_flags_t, fault_flag0), (uint8_t)(1u << 3), "F0", "IBATOCPSTAT" },
    { offsetof(bq25798_interrupt_flags_t, fault_flag0), (uint8_t)(1u << 2), "F0", "CONVOCPSTAT" },
    { offsetof(bq25798_interrupt_flags_t, fault_flag0), (uint8_t)(1u << 1), "F0", "VAC2OVPSTAT" },
    { offsetof(bq25798_interrupt_flags_t, fault_flag0), (uint8_t)(1u << 0), "F0", "VAC1OVPSTAT" },

    { offsetof(bq25798_interrupt_flags_t, fault_flag1), (uint8_t)(1u << 7), "F1", "VSYSSHORTFLAG" },
    { offsetof(bq25798_interrupt_flags_t, fault_flag1), (uint8_t)(1u << 6), "F1", "VSYSOVPFLAG" },
    { offsetof(bq25798_interrupt_flags_t, fault_flag1), (uint8_t)(1u << 5), "F1", "OTGOVPFLAG" },
    { offsetof(bq25798_interrupt_flags_t, fault_flag1), (uint8_t)(1u << 4), "F1", "OTGUVPFLAG" },
    { offsetof(bq25798_interrupt_flags_t, fault_flag1), (uint8_t)(1u << 2), "F1", "TSHUTFLAG" },
};

typedef struct {
    size_t offset;
    const char *prefix;
} bq25798_register_desc_t;

static const bq25798_register_desc_t s_bq25798_registers[] = {
    { offsetof(bq25798_interrupt_flags_t, charger_flag0), "C0" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag1), "C1" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag2), "C2" },
    { offsetof(bq25798_interrupt_flags_t, charger_flag3), "C3" },
    { offsetof(bq25798_interrupt_flags_t, fault_flag0), "F0" },
    { offsetof(bq25798_interrupt_flags_t, fault_flag1), "F1" },
};

static void bq25798_append_reason_token(char *buffer, size_t buffer_len, const char *prefix, const char *label)
{
    if (buffer == NULL || buffer_len == 0) {
        return;
    }

    size_t used = 0;
    while (used < buffer_len && buffer[used] != '\0') {
        ++used;
    }
    if (used >= buffer_len - 1) {
        buffer[buffer_len - 1] = '\0';
        return;
    }

    if (used > 0) {
        buffer[used++] = ' ';
        if (used >= buffer_len - 1) {
            buffer[buffer_len - 1] = '\0';
            return;
        }
    }

    int written = snprintf(buffer + used, buffer_len - used, "%s:%s", prefix, label);
    if (written < 0) {
        buffer[buffer_len - 1] = '\0';
    }
}

static void bq25798_format_reason(char *buffer, size_t buffer_len, const bq25798_interrupt_flags_t *flags)
{
    if (buffer == NULL || buffer_len == 0 || flags == NULL) {
        return;
    }

    buffer[0] = '\0';

    uint8_t known_masks[sizeof(bq25798_interrupt_flags_t)] = {0};
    for (size_t idx = 0; idx < (sizeof(s_bq25798_flag_desc) / sizeof(s_bq25798_flag_desc[0])); ++idx) {
        const bq25798_flag_desc_t *entry = &s_bq25798_flag_desc[idx];
        if (entry->offset < sizeof(bq25798_interrupt_flags_t)) {
            known_masks[entry->offset] = (uint8_t)(known_masks[entry->offset] | entry->mask);
        }
    }

    const uint8_t *raw = (const uint8_t *)flags;
    for (size_t idx = 0; idx < (sizeof(s_bq25798_flag_desc) / sizeof(s_bq25798_flag_desc[0])); ++idx) {
        const bq25798_flag_desc_t *entry = &s_bq25798_flag_desc[idx];
        if (entry->offset >= sizeof(bq25798_interrupt_flags_t)) {
            continue;
        }

        const uint8_t value = raw[entry->offset];
        if ((value & entry->mask) != 0u) {
            bq25798_append_reason_token(buffer, buffer_len, entry->prefix, entry->label);
        }
    }

    for (size_t idx = 0; idx < (sizeof(s_bq25798_registers) / sizeof(s_bq25798_registers[0])); ++idx) {
        const bq25798_register_desc_t *reg = &s_bq25798_registers[idx];
        if (reg->offset >= sizeof(bq25798_interrupt_flags_t)) {
            continue;
        }

        const uint8_t value = raw[reg->offset];
        const uint8_t unknown = (uint8_t)(value & (uint8_t)~known_masks[reg->offset]);
        if (unknown != 0u) {
            char label[8];
            (void)snprintf(label, sizeof(label), "0x%02X", (unsigned)unknown);
            bq25798_append_reason_token(buffer, buffer_len, reg->prefix, label);
        }
    }

    if (buffer[0] == '\0') {
        (void)snprintf(buffer, buffer_len, "no bits asserted");
    }
}

static void interrupt_dispatcher_process_mcp23017_porta(void)
{
    app_device_handles_t *handles = app_device_handles_get();
    if (handles == NULL || handles->mcp23017 == NULL) {
        ESP_LOGW(TAG, "MCP23017 handle unavailable for interrupt processing");
        return;
    }

    mcp23017_interrupt_status_t status = {0};
    esp_err_t err = mcp23017_interrupt_get_status(handles->mcp23017, &status);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read MCP23017 interrupt status: %s", esp_err_to_name(err));
        return;
    }

    handles->last_mcp23017_int = status;

    const uint16_t relevant_flags = status.flags & MCP23017_PORTA_INTERRUPT_MASK;
    if (relevant_flags == 0) {
        ESP_LOGI(TAG, "MCP23017 port A interrupt with no mapped bits (flags=0x%04X)", status.flags);
        return;
    }

    for (size_t idx = 0; idx < (sizeof(s_mcp23017_porta_pins) / sizeof(s_mcp23017_porta_pins[0])); ++idx) {
        const mcp23017_porta_pin_t *pin = &s_mcp23017_porta_pins[idx];
        if ((relevant_flags & pin->mask) == 0) {
            continue;
        }

        const bool level_high = (status.captured & pin->mask) != 0;
        ESP_LOGI(TAG, "MCP23017 port A: %s level=%s", pin->label, level_high ? "HIGH" : "LOW");
    }
}

static void interrupt_dispatcher_process_bq25798(void)
{
    if (!bq25798_is_initialised()) {
        ESP_LOGW(TAG, "BQ25798 interrupt while driver uninitialised");
        return;
    }

    bq25798_interrupt_flags_t flags = {0};
    esp_err_t err = bq25798_read_interrupt_flags(&flags);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read BQ25798 interrupt flags: %s", esp_err_to_name(err));
        return;
    }

    app_device_handles_t *handles = app_device_handles_get();
    if (handles != NULL) {
        handles->last_bq25798_flags = flags;
    }

    ESP_LOGI(TAG,
             "BQ25798 interrupt: C0=0x%02X C1=0x%02X C2=0x%02X C3=0x%02X F0=0x%02X F1=0x%02X",
             (unsigned)flags.charger_flag0,
             (unsigned)flags.charger_flag1,
             (unsigned)flags.charger_flag2,
             (unsigned)flags.charger_flag3,
             (unsigned)flags.fault_flag0,
             (unsigned)flags.fault_flag1);

    char reason[160];
    bq25798_format_reason(reason, sizeof(reason), &flags);
    ESP_LOGI(TAG, "BQ25798 reason: %s", reason);
}

static void interrupt_dispatcher_process_sx126x_dio1(void)
{
    app_device_handles_t *handles = app_device_handles_get();
    if ((handles == NULL) || (handles->sx126x_hal_ctx == NULL)) {
        ESP_LOGW(TAG, "SX126x interrupt without an initialized context");
        return;
    }

    sx126x_hal_esp32_ctx_t *ctx = handles->sx126x_hal_ctx;
    sx126x_irq_mask_t irq_mask = SX126X_IRQ_NONE;

    sx126x_status_t status = sx126x_get_irq_status(ctx, &irq_mask);
    if (status != SX126X_STATUS_OK) {
        ESP_LOGE(TAG, "SX126x get_irq_status failed (status=%d)", (int)status);
        return;
    }

    if (irq_mask == SX126X_IRQ_NONE) {
        ESP_LOGW(TAG, "SX126x interrupt but no IRQ bits set");
        return;
    }

    sx126x_status_t clear_status = sx126x_clear_irq_status(ctx, irq_mask);
    if (clear_status != SX126X_STATUS_OK) {
        ESP_LOGW(TAG, "SX126x clear_irq_status failed (status=%d)", (int)clear_status);
    }

    sx126x_irq_mask_t remaining_mask = irq_mask;

    const sx126x_irq_mask_t tx_mask = (sx126x_irq_mask_t)(irq_mask & (SX126X_IRQ_TX_DONE | SX126X_IRQ_TIMEOUT));
    if (tx_mask != SX126X_IRQ_NONE) {
        if (s_sx126x_tx_irq_queue != NULL) {
            (void)xQueueOverwrite(s_sx126x_tx_irq_queue, &tx_mask);
        }
    }

    if ((irq_mask & SX126X_IRQ_RX_DONE) != 0U) {
        remaining_mask = (sx126x_irq_mask_t)(remaining_mask & (sx126x_irq_mask_t)~SX126X_IRQ_RX_DONE);

        sx126x_rx_buffer_status_t buffer_status = { 0 };
        status = sx126x_get_rx_buffer_status(ctx, &buffer_status);
        if (status != SX126X_STATUS_OK) {
            ESP_LOGE(TAG, "SX126x get_rx_buffer_status failed (status=%d)", (int)status);
            return;
        }

        const uint8_t payload_len = buffer_status.pld_len_in_bytes;
        const uint8_t buffer_offset = buffer_status.buffer_start_pointer;

        uint8_t payload[255];
        size_t copy_len = payload_len;
        bool truncated = false;
        if (copy_len > sizeof(payload)) {
            copy_len = sizeof(payload);
            truncated = true;
        }

        if (copy_len > 0U) {
            status = sx126x_read_buffer(ctx, buffer_offset, payload, (uint8_t)copy_len);
            if (status != SX126X_STATUS_OK) {
                ESP_LOGE(TAG, "SX126x read_buffer failed (status=%d)", (int)status);
                copy_len = 0U;
            }
        }

        sx126x_pkt_status_lora_t pkt_status = { 0 };
        sx126x_status_t pkt_status_result = sx126x_get_lora_pkt_status(ctx, &pkt_status);
        if (pkt_status_result != SX126X_STATUS_OK) {
            ESP_LOGW(TAG, "SX126x get_lora_pkt_status failed (status=%d)", (int)pkt_status_result);
        }

        const uint64_t rx_timestamp_ms = (uint64_t)(esp_timer_get_time() / 1000ULL);
        bool queued = false;

        if (s_sx126x_rx_queue != NULL) {
            const size_t alloc_size = sizeof(sx126x_rx_event_t) + copy_len;
            sx126x_rx_event_t *event = (sx126x_rx_event_t *)heap_caps_malloc(alloc_size, MALLOC_CAP_8BIT);
            if (event == NULL) {
                ESP_LOGW(TAG, "Failed to allocate SX126x RX event (len=%u)", (unsigned)copy_len);
            } else {
                event->payload_len = payload_len;
                event->copy_len = (uint8_t)copy_len;
                event->buffer_offset = buffer_offset;
                event->truncated = truncated;
                event->rssi_dbm = pkt_status.rssi_pkt_in_dbm;
                event->snr_db = pkt_status.snr_pkt_in_db;
                event->signal_rssi_dbm = pkt_status.signal_rssi_pkt_in_dbm;
                event->rx_timestamp_ms = rx_timestamp_ms;
                if (copy_len > 0U) {
                    memcpy(event->payload, payload, copy_len);
                }

                if (xQueueSend(s_sx126x_rx_queue, &event, 0) == pdTRUE) {
                    queued = true;
                } else {
                    ESP_LOGW(TAG, "SX126x RX queue full; dropping frame");
                    heap_caps_free(event);
                }
            }
        }

        if (!queued) {
            ESP_LOGI(TAG,
                     "SX126x RxDone: len=%u offset=0x%02X RSSI=%d dBm SNR=%d dB signalRSSI=%d dBm%s",
                     (unsigned)payload_len,
                     (unsigned)buffer_offset,
                     (int)pkt_status.rssi_pkt_in_dbm,
                     (int)pkt_status.snr_pkt_in_db,
                     (int)pkt_status.signal_rssi_pkt_in_dbm,
                     truncated ? " (truncated)" : "");

            if (copy_len > 0U) {
                ESP_LOG_BUFFER_HEX_LEVEL(TAG, payload, copy_len, ESP_LOG_INFO);
                if (truncated) {
                    ESP_LOGW(TAG, "RX payload truncated; skipping decode");
                } else {
                    log_mesh_packet_frame(payload,
                                          copy_len,
                                          rx_timestamp_ms,
                                          (int16_t)pkt_status.rssi_pkt_in_dbm,
                                          (int16_t)pkt_status.snr_pkt_in_db,
                                          (int16_t)pkt_status.signal_rssi_pkt_in_dbm);
                }
            }
        }

        if (remaining_mask != SX126X_IRQ_NONE) {
            ESP_LOGW(TAG, "SX126x additional IRQ bits set: 0x%04X", (unsigned)remaining_mask);
        }

        sx126x_status_t restart_status = sx126x_set_rx_with_timeout_in_rtc_step(ctx, SX126X_RX_CONTINUOUS);
        if (restart_status != SX126X_STATUS_OK) {
            ESP_LOGE(TAG, "SX126x failed to restart continuous RX (status=%d)", (int)restart_status);
        }

        return;
    }

    if ((irq_mask & SX126X_IRQ_TX_DONE) != 0U) {
        ESP_LOGI(TAG, "SX126x TxDone");
        remaining_mask = (sx126x_irq_mask_t)(remaining_mask & (sx126x_irq_mask_t)~SX126X_IRQ_TX_DONE);
    }

    if ((irq_mask & SX126X_IRQ_TIMEOUT) != 0U) {
        ESP_LOGW(TAG, "SX126x timeout IRQ (mask=0x%04X)", (unsigned)irq_mask);
        remaining_mask = (sx126x_irq_mask_t)(remaining_mask & (sx126x_irq_mask_t)~SX126X_IRQ_TIMEOUT);
    }

    if (remaining_mask != SX126X_IRQ_NONE) {
        ESP_LOGW(TAG, "SX126x interrupt with unexpected mask 0x%04X", (unsigned)remaining_mask);
    }
}

static void interrupt_dispatcher_process_channel(interrupt_channel_t channel)
{
    switch (channel) {
    case INTERRUPT_CHANNEL_BQ25798:
        interrupt_dispatcher_process_bq25798();
        break;
    case INTERRUPT_CHANNEL_MCP23017_PORTA:
        interrupt_dispatcher_process_mcp23017_porta();
        break;
    case INTERRUPT_CHANNEL_SX126X_DIO1:
        interrupt_dispatcher_process_sx126x_dio1();
        break;
    case INTERRUPT_CHANNEL_ADS1115:
    case INTERRUPT_CHANNEL_MCP23017_PORTB:
    case INTERRUPT_CHANNEL_COUNT:
    default:
        break;
    }
}

static void interrupt_dispatcher_worker(void *arg)
{
    (void)arg;
    interrupt_event_t event;

    for (;;) {
        if (xQueueReceive(s_event_queue, &event, portMAX_DELAY) == pdTRUE) {
            interrupt_dispatcher_process_channel(event.channel);
        }
    }
}

static void sx126x_tx_task(void *arg)
{
    (void)arg;

    for (;;) {
        sx126x_tx_item_t *item = NULL;
        if (xQueueReceive(s_sx126x_tx_queue, &item, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        if (item == NULL) {
            continue;
        }

        const uint64_t tx_timestamp_ms = (uint64_t)(esp_timer_get_time() / 1000ULL);
        ESP_LOGI(TAG,
                 "SX126x TX queue: len=%u timestamp=%llu ms",
                 (unsigned)item->frame_len,
                 (unsigned long long)tx_timestamp_ms);

        esp_err_t tx_err = sx126x_send_mesh_frame_now(item->frame, item->frame_len);
        if (tx_err != ESP_OK) {
            ESP_LOGW(TAG, "SX126x TX failed: %s", esp_err_to_name(tx_err));

            esp_err_t resume_err = sx126x_resume_listen();
            if (resume_err != ESP_OK) {
                ESP_LOGW(TAG, "SX126x resume listen failed: %s", esp_err_to_name(resume_err));
            }
        } else {
            ESP_LOGD(TAG, "SX126x TX complete (len=%u)", (unsigned)item->frame_len);
        }

        heap_caps_free(item);
    }
}

static esp_err_t sx126x_tx_pipeline_init(void)
{
    if (s_sx126x_tx_queue == NULL) {
        s_sx126x_tx_queue = xQueueCreate(8, sizeof(sx126x_tx_item_t *));
        if (s_sx126x_tx_queue == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    if (s_sx126x_tx_irq_queue == NULL) {
        s_sx126x_tx_irq_queue = xQueueCreate(1, sizeof(sx126x_irq_mask_t));
        if (s_sx126x_tx_irq_queue == NULL) {
            vQueueDelete(s_sx126x_tx_queue);
            s_sx126x_tx_queue = NULL;
            return ESP_ERR_NO_MEM;
        }
    }

    if (s_sx126x_tx_task == NULL) {
        BaseType_t created = xTaskCreate(sx126x_tx_task,
                                         "sx126x_tx",
                                         4096,
                                         NULL,
                                         tskIDLE_PRIORITY + 4,
                                         &s_sx126x_tx_task);
        if (created != pdPASS) {
            vQueueDelete(s_sx126x_tx_queue);
            s_sx126x_tx_queue = NULL;
            vQueueDelete(s_sx126x_tx_irq_queue);
            s_sx126x_tx_irq_queue = NULL;
            return ESP_ERR_NO_MEM;
        }
    }

    (void)sx126x_force_listen();

    return ESP_OK;
}

static void sx126x_tx_pipeline_deinit(void)
{
    if (s_sx126x_tx_task != NULL) {
        TaskHandle_t task = s_sx126x_tx_task;
        s_sx126x_tx_task = NULL;
        vTaskDelete(task);
    }

    if (s_sx126x_tx_queue != NULL) {
        sx126x_tx_item_t *pending = NULL;
        while (xQueueReceive(s_sx126x_tx_queue, &pending, 0) == pdTRUE) {
            if (pending != NULL) {
                heap_caps_free(pending);
            }
        }

        QueueHandle_t queue = s_sx126x_tx_queue;
        s_sx126x_tx_queue = NULL;
        vQueueDelete(queue);
    }

    if (s_sx126x_tx_irq_queue != NULL) {
        QueueHandle_t queue = s_sx126x_tx_irq_queue;
        s_sx126x_tx_irq_queue = NULL;
        vQueueDelete(queue);
    }
}

static void sx126x_rx_task(void *arg)
{
    (void)arg;

    for (;;) {
        sx126x_rx_event_t *event = NULL;
        if (xQueueReceive(s_sx126x_rx_queue, &event, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        if (event == NULL) {
            continue;
        }

        ESP_LOGI(TAG,
                 "SX126x RxDone: len=%u offset=0x%02X RSSI=%d dBm SNR=%d dB signalRSSI=%d dBm%s",
                 (unsigned)event->payload_len,
                 (unsigned)event->buffer_offset,
                 (int)event->rssi_dbm,
                 (int)event->snr_db,
                 (int)event->signal_rssi_dbm,
                 event->truncated ? " (truncated)" : "");

        if (event->copy_len > 0U) {
            ESP_LOG_BUFFER_HEX_LEVEL(TAG, event->payload, event->copy_len, ESP_LOG_INFO);
            if (event->truncated) {
                ESP_LOGW(TAG, "RX payload truncated; skipping decode");
            } else {
                log_mesh_packet_frame(event->payload,
                                      event->copy_len,
                                      event->rx_timestamp_ms,
                                      event->rssi_dbm,
                                      event->snr_db,
                                      event->signal_rssi_dbm);
            }
        }

        heap_caps_free(event);
    }
}

static esp_err_t sx126x_rx_pipeline_init(void)
{
    if (s_sx126x_rx_queue == NULL) {
        s_sx126x_rx_queue = xQueueCreate(4, sizeof(sx126x_rx_event_t *));
        if (s_sx126x_rx_queue == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    if (s_sx126x_rx_task == NULL) {
        BaseType_t created = xTaskCreate(sx126x_rx_task,
                                         "sx126x_rx",
                                         4096,
                                         NULL,
                                         tskIDLE_PRIORITY + 4,
                                         &s_sx126x_rx_task);
        if (created != pdPASS) {
            vQueueDelete(s_sx126x_rx_queue);
            s_sx126x_rx_queue = NULL;
            return ESP_ERR_NO_MEM;
        }
    }

    (void)sx126x_force_listen();

    return ESP_OK;
}

static void sx126x_rx_pipeline_deinit(void)
{
    if (s_sx126x_rx_task != NULL) {
        TaskHandle_t task = s_sx126x_rx_task;
        s_sx126x_rx_task = NULL;
        vTaskDelete(task);
    }

    if (s_sx126x_rx_queue != NULL) {
        sx126x_rx_event_t *pending = NULL;
        while (xQueueReceive(s_sx126x_rx_queue, &pending, 0) == pdTRUE) {
            if (pending != NULL) {
                heap_caps_free(pending);
            }
        }

        QueueHandle_t queue = s_sx126x_rx_queue;
        s_sx126x_rx_queue = NULL;
        vQueueDelete(queue);
    }
}

static esp_err_t interrupt_dispatcher_start_worker(void)
{
    if (s_event_queue == NULL) {
        s_event_queue = xQueueCreate(16, sizeof(interrupt_event_t));
        if (s_event_queue == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    if (s_worker_task == NULL) {
        BaseType_t created = xTaskCreate(interrupt_dispatcher_worker,
                                         "int_dispatcher",
                                         4096,
                                         NULL,
                                         tskIDLE_PRIORITY + 5,
                                         &s_worker_task);
        if (created != pdPASS) {
            vQueueDelete(s_event_queue);
            s_event_queue = NULL;
            return ESP_ERR_NO_MEM;
        }
    }

    return ESP_OK;
}

static void interrupt_dispatcher_stop_worker(void)
{
    if (s_worker_task != NULL) {
        TaskHandle_t task = s_worker_task;
        s_worker_task = NULL;
        vTaskDelete(task);
    }

    if (s_event_queue != NULL) {
        QueueHandle_t queue = s_event_queue;
        s_event_queue = NULL;
        vQueueDelete(queue);
    }
}

static esp_err_t configure_gpio_inputs(void)
{
    uint64_t mask = 0;
    for (size_t idx = 0; idx < (sizeof(s_sources) / sizeof(s_sources[0])); ++idx) {
        mask |= (1ULL << (unsigned)s_sources[idx].gpio);
    }

    gpio_config_t cfg = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    // Most INT lines idle high and assert low; SX126x DIO1 asserts high so it is reconfigured later.
    esp_err_t err = gpio_config(&cfg);
    if (err != ESP_OK) {
        return err;
    }

    return ESP_OK;
}

esp_err_t interrupt_dispatcher_init(void)
{
    if (s_initialised) {
        return ESP_OK;
    }

    s_next_pkt_id = 1U;

    esp_err_t err = configure_gpio_inputs();
    ESP_RETURN_ON_ERROR(err, TAG, "GPIO configuration failed");

    err = interrupt_dispatcher_start_worker();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start interrupt worker task: %s", esp_err_to_name(err));
        return err;
    }

    err = sx126x_tx_pipeline_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start SX126x TX task: %s", esp_err_to_name(err));
        interrupt_dispatcher_stop_worker();
        return err;
    }

    err = sx126x_rx_pipeline_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start SX126x RX task: %s", esp_err_to_name(err));
        sx126x_tx_pipeline_deinit();
        interrupt_dispatcher_stop_worker();
        return err;
    }

    err = gpio_install_isr_service(INTERRUPT_ISR_FLAGS);
    if (err == ESP_ERR_INVALID_STATE) {
        err = ESP_OK;
        s_owns_isr_service = false;
    } else if (err == ESP_OK) {
        s_owns_isr_service = true;
    }
    ESP_RETURN_ON_ERROR(err, TAG, "Failed to install ISR service");

    const size_t source_count = sizeof(s_sources) / sizeof(s_sources[0]);
    size_t registered = 0;

    for (size_t idx = 0; idx < source_count; ++idx) {
        const interrupt_source_t *source = &s_sources[idx];

        gpio_int_type_t intr_type = GPIO_INTR_NEGEDGE;
        if (source->channel == INTERRUPT_CHANNEL_SX126X_DIO1) {
            intr_type = GPIO_INTR_POSEDGE;
            (void)gpio_set_pull_mode(source->gpio, GPIO_PULLDOWN_ONLY);
        }

        err = gpio_set_intr_type(source->gpio, intr_type);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to set interrupt type for GPIO %d: %s", (int)source->gpio, esp_err_to_name(err));
            goto fail;
        }

        err = gpio_isr_handler_add(source->gpio, interrupt_dispatcher_isr, (void *)source);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to register ISR for GPIO %d: %s", (int)source->gpio, esp_err_to_name(err));
            goto fail;
        }

        ++registered;
    }

    s_initialised = true;
    ESP_LOGI(TAG, "Interrupt dispatcher initialised for %u channels", (unsigned)INTERRUPT_CHANNEL_COUNT);
    return ESP_OK;

fail:
    for (size_t idx = 0; idx < registered; ++idx) {
        (void)gpio_isr_handler_remove(s_sources[idx].gpio);
    }

    if (s_owns_isr_service) {
        gpio_uninstall_isr_service();
        s_owns_isr_service = false;
    }

    sx126x_tx_pipeline_deinit();
    sx126x_rx_pipeline_deinit();
    interrupt_dispatcher_stop_worker();

    return err;
}

esp_err_t interrupt_dispatcher_deinit(void)
{
    if (!s_initialised) {
        return ESP_OK;
    }

    for (size_t idx = 0; idx < (sizeof(s_sources) / sizeof(s_sources[0])); ++idx) {
        (void)gpio_isr_handler_remove(s_sources[idx].gpio);
    }

    if (s_owns_isr_service) {
        gpio_uninstall_isr_service();
        s_owns_isr_service = false;
    }

    sx126x_tx_pipeline_deinit();
    sx126x_rx_pipeline_deinit();
    interrupt_dispatcher_stop_worker();

    s_initialised = false;
    return ESP_OK;
}
