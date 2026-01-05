#include "gps_daily_task.h"

#include <stdbool.h>
#include <string.h>

#include "app_devices.h"
#include "app_nvs.h"
#include "ds3231.h"
#include "interrupt_dispatcher.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gps_uart.h"
#include "mesh_packet.h"
#include "packets_payload_install.h"
#include "sdkconfig.h"
#include "esp_system.h"

#include <math.h>

#define GPS_DAILY_TASK_STACK_SIZE 4096U
#define GPS_DAILY_TASK_PRIORITY (tskIDLE_PRIORITY + 3)
#define GPS_DAILY_START_DELAY_MS 5000U

#if CONFIG_GS_GPS_SYNC_ENABLE
#define GPS_DAILY_INTERVAL_MS ((uint32_t)CONFIG_GS_GPS_SYNC_INTERVAL_MINUTES * 60U * 1000U)
#define GPS_DAILY_LOCK_TIMEOUT_MS ((uint32_t)CONFIG_GS_GPS_SYNC_LOCK_TIMEOUT_SECONDS * 1000U)
#define GPS_DAILY_POLL_INTERVAL_MS ((uint32_t)CONFIG_GS_GPS_SYNC_POLL_INTERVAL_MS)
#else
#define GPS_DAILY_INTERVAL_MS 0U
#define GPS_DAILY_LOCK_TIMEOUT_MS 0U
#define GPS_DAILY_POLL_INTERVAL_MS 0U
#endif

static const char *TAG = "gps_daily";

static TaskHandle_t s_gps_daily_task;

static void gps_daily_task(void *arg);
static void gps_daily_run_once(void);
static uint8_t gps_daily_calc_day_of_week(int year, int month, int day);
static esp_err_t gps_daily_send_install_packet(const gps_uart_fix_t *fix);

esp_err_t gps_daily_task_start(void)
{
#if !CONFIG_GS_GPS_SYNC_ENABLE
    ESP_LOGI(TAG, "GPS daily sync disabled via menuconfig");
    return ESP_OK;
#endif

    if (s_gps_daily_task != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    BaseType_t created = xTaskCreate(
        gps_daily_task,
        "gps_daily_sync",
        GPS_DAILY_TASK_STACK_SIZE,
        NULL,
        GPS_DAILY_TASK_PRIORITY,
        &s_gps_daily_task);

    if (created != pdPASS) {
        s_gps_daily_task = NULL;
        ESP_LOGE(TAG, "Failed to create GPS daily task");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "GPS daily task started");
    return ESP_OK;
}

static void gps_daily_task(void *arg)
{
    (void)arg;

    vTaskDelay(pdMS_TO_TICKS(GPS_DAILY_START_DELAY_MS));

#if CONFIG_GS_GPS_SYNC_ENABLE
    ESP_LOGI(TAG,
             "GPS sync interval=%u min lock_timeout=%u s poll_interval=%u ms",
             (unsigned)CONFIG_GS_GPS_SYNC_INTERVAL_MINUTES,
             (unsigned)CONFIG_GS_GPS_SYNC_LOCK_TIMEOUT_SECONDS,
             (unsigned)CONFIG_GS_GPS_SYNC_POLL_INTERVAL_MS);
#endif

    while (true) {
        gps_daily_run_once();
        vTaskDelay(pdMS_TO_TICKS(GPS_DAILY_INTERVAL_MS));
    }
}

#if CONFIG_GS_GPS_SYNC_ENABLE
static void gps_daily_run_once(void)
{
    app_device_handles_t *handles = app_device_handles_get();
    if (handles == NULL) {
        ESP_LOGW(TAG, "Device handles unavailable");
        return;
    }

    if (handles->ds3231 == NULL) {
        ESP_LOGW(TAG, "DS3231 handle missing; skipping GPS sync");
        return;
    }

    gps_uart_config_t cfg;
    gps_uart_get_default_config(&cfg);

    gps_uart_handle_t gps_handle = NULL;
    bool started_here = false;
    esp_err_t err = gps_uart_start(&cfg, handles, &gps_handle);
    if (err == ESP_OK) {
        started_here = true;
        ESP_LOGI(TAG, "GPS reader started for daily sync");
    } else if (err == ESP_ERR_INVALID_STATE) {
        gps_handle = handles->gps_uart;
        if (gps_handle == NULL) {
            ESP_LOGW(TAG, "GPS already active but handle missing; aborting sync");
            return;
        }
        ESP_LOGI(TAG, "GPS already active; reusing existing handle");
    } else {
        ESP_LOGE(TAG, "Failed to start GPS reader: %s", esp_err_to_name(err));
        return;
    }

    const uint64_t start_ms = (uint64_t)(esp_timer_get_time() / 1000ULL);
    bool lock_acquired = false;
    bool zda_ready = false;
    gps_uart_fix_t fix = { 0 };
    struct tm zda_time = { 0 };

    while (true) {
        const uint64_t now_ms = (uint64_t)(esp_timer_get_time() / 1000ULL);

        if (!lock_acquired) {
            gps_uart_fix_t candidate = { 0 };
            if (gps_uart_get_last_fix(gps_handle, &candidate) == ESP_OK &&
                candidate.has_fix && candidate.has_position) {
                const uint64_t age_ms = (candidate.last_update_ms <= now_ms) ?
                                           (now_ms - candidate.last_update_ms) :
                                           0U;
                if (age_ms <= GPS_DAILY_LOCK_TIMEOUT_MS) {
                    fix = candidate;
                    lock_acquired = true;
                }
            }
        }

        if (!zda_ready) {
            struct tm candidate_time = { 0 };
            uint64_t candidate_age_ms = 0;
            if (gps_uart_get_last_zda(gps_handle, &candidate_time, &candidate_age_ms) == ESP_OK &&
                candidate_age_ms <= GPS_DAILY_LOCK_TIMEOUT_MS) {
                zda_time = candidate_time;
                zda_ready = true;
            }
        }

        if ((now_ms - start_ms) >= GPS_DAILY_LOCK_TIMEOUT_MS) {
            break;
        }

        if (lock_acquired && zda_ready) {
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(GPS_DAILY_POLL_INTERVAL_MS));
    }

    if (!lock_acquired) {
        ESP_LOGW(TAG, "GPS lock not acquired within timeout");
        if (started_here) {
            (void)gps_uart_turn_off();
        }
        return;
    }

    if (!zda_ready) {
        ESP_LOGW(TAG, "GNZDA timestamp not received; skipping RTC update");
    }

    if (zda_ready) {
        const int year = zda_time.tm_year + 1900;
        const int month = zda_time.tm_mon + 1;
        const int day = zda_time.tm_mday;

        const bool use_century_bit = (year >= 2100);
        const int base_year = use_century_bit ? 2100 : 2000;

        ds3231_datetime_t datetime = {
            .seconds = (uint8_t)zda_time.tm_sec,
            .minutes = (uint8_t)zda_time.tm_min,
            .hours = (uint8_t)zda_time.tm_hour,
            .use_12h_format = false,
            .is_pm = false,
            .day_of_week = gps_daily_calc_day_of_week(year, month, day),
            .day = (uint8_t)day,
            .month = (uint8_t)month,
            .century = use_century_bit,
            .year = (uint8_t)(year - base_year),
        };

        esp_err_t rtc_err = ds3231_set_datetime(handles->ds3231, &datetime);
        if (rtc_err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to update DS3231: %s", esp_err_to_name(rtc_err));
        } else {
            ESP_LOGI(TAG, "DS3231 updated from GNZDA: %04d-%02d-%02d %02d:%02d:%02d",
                     year, month, day,
                     zda_time.tm_hour, zda_time.tm_min, zda_time.tm_sec);
        }
    }

    if (fix.has_position) {
        app_nvs_location_t location = { 0 };
        location.latitude_deg = fix.latitude_deg;
        location.longitude_deg = fix.longitude_deg;
        location.speed_knots = fix.has_speed ? fix.speed_knots : 0.0;
        location.course_deg = fix.has_course ? fix.course_deg : 0.0;
        location.last_update_ms = fix.last_update_ms;

        if (fix.has_timestamp) {
            location.timestamp = fix.timestamp;
        } else if (zda_ready) {
            location.timestamp = zda_time;
        } else {
            memset(&location.timestamp, 0, sizeof(location.timestamp));
        }

        esp_err_t store_err = app_nvs_store_location(&location);
        if (store_err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to store location: %s", esp_err_to_name(store_err));
        } else {
            ESP_LOGI(TAG, "Location stored: lat=%.6f lon=%.6f", fix.latitude_deg, fix.longitude_deg);
        }

        bool installed = false;
        bool has_installed_entry = false;
        esp_err_t installed_err = app_nvs_load_installed(&installed, &has_installed_entry);
        if (installed_err != ESP_OK) {
            ESP_LOGW(TAG, "Failed to read installed flag: %s", esp_err_to_name(installed_err));
        } else if (!installed) {
            ESP_LOGI(TAG, "Device not marked installed; broadcasting INSTALL packet");
            esp_err_t install_send_err = gps_daily_send_install_packet(&fix);
            if (install_send_err != ESP_OK) {
                ESP_LOGW(TAG, "INSTALL packet send failed: %s", esp_err_to_name(install_send_err));
            }
        } else {
            ESP_LOGD(TAG, "Device already installed; skipping INSTALL broadcast");
        }
    } else {
        ESP_LOGW(TAG, "GPS fix available without position; skipping location storage");
    }

    if (started_here) {
        esp_err_t stop_err = gps_uart_turn_off();
        if (stop_err != ESP_OK) {
            ESP_LOGW(TAG, "Failed to turn off GPS: %s", esp_err_to_name(stop_err));
        }
    }

    ESP_LOGI(TAG, "Daily GPS sync complete (lock=%s, zda=%s)",
             lock_acquired ? "yes" : "no",
             zda_ready ? "yes" : "no");
}
#else
static void gps_daily_run_once(void)
{
    // GPS sync disabled; nothing to do.
}
#endif

static esp_err_t gps_daily_send_install_packet(const gps_uart_fix_t *fix)
{
    if ((fix == NULL) || !fix->has_position) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!isfinite(fix->latitude_deg) || !isfinite(fix->longitude_deg)) {
        return ESP_ERR_INVALID_ARG;
    }

    packets_payload_install_t payload;
    packets_payload_install_init(&payload);
    payload.node_id = (uint16_t)CONFIG_GS_NODE_ID;
    payload.latitude_e7 = (int32_t)llround(fix->latitude_deg * 1e7);
    payload.longitude_e7 = (int32_t)llround(fix->longitude_deg * 1e7);
    if (fix->has_altitude && isfinite(fix->altitude_m)) {
        payload.altitude_mm = (int32_t)llround(fix->altitude_m * 1000.0);
    } else {
        payload.altitude_mm = 0;
    }

    uint8_t payload_buf[PACKETS_PAYLOAD_INSTALL_ENCODED_SIZE];
    size_t payload_len = 0;
    esp_err_t err = packets_payload_install_encode(&payload, payload_buf, sizeof(payload_buf), &payload_len);
    if (err != ESP_OK) {
        return err;
    }

    mesh_pkt_header_t header = {0};
    header.signature[0] = MESH_PKT_SIGNATURE0;
    header.signature[1] = MESH_PKT_SIGNATURE1;
    header.protocol_version = 1;
    header.pkt_type = MESH_PKT_TYPE_INSTALL;
    header.pkt_id = interrupt_dispatcher_next_pkt_id();
    header.frag_info = 0;
    header.src_node_id = (uint16_t)CONFIG_GS_NODE_ID;
    header.dst_node_id = 0x0000;
    header.hop_limit = 5;
    header.flags = MESH_PKT_FLAG_FLOOD;
    header.payload_len = (uint8_t)payload_len;
    header.reserved = 0;

    uint8_t frame[MESH_PKT_HEADER_SIZE + PACKETS_PAYLOAD_INSTALL_ENCODED_SIZE];
    size_t frame_written = 0;
    err = mesh_packet_encode(&header, payload_buf, payload_len, frame, sizeof(frame), &frame_written);
    if (err != ESP_OK) {
        return err;
    }

    ESP_LOGI(TAG,
             "Sending INSTALL packet: node=0x%04X lat=%.7f lon=%.7f alt_mm=%d len=%u",
             (unsigned)payload.node_id,
             fix->latitude_deg,
             fix->longitude_deg,
             (int)payload.altitude_mm,
             (unsigned)frame_written);

    return interrupt_dispatcher_send_mesh_frame(frame, frame_written);
}

static uint8_t gps_daily_calc_day_of_week(int year, int month, int day)
{
    if (month < 3) {
        month += 12;
        year -= 1;
    }

    const int K = year % 100;
    const int J = year / 100;
    const int h = (day + (13 * (month + 1)) / 5 + K + (K / 4) + (J / 4) + (5 * J)) % 7;

    const int d = ((h + 6) % 7) + 1;
    return (uint8_t)d;
}
