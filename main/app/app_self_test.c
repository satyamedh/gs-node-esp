#include "app_self_test.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ads1115.h"
#include "app_devices.h"
#include "bme280.h"
#include "ds3231.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "veml7700.h"

static const char *TAG = "app_self_test";

static app_self_test_results_t s_results;

typedef esp_err_t (*app_self_test_fn_t)(app_device_handles_t *handles, app_self_test_entry_t *entry);

static void app_self_test_reset(void);
static void app_self_test_record(app_self_test_component_t component,
                                 const char *name,
                                 esp_err_t result);
static esp_err_t app_self_test_run_component(app_device_handles_t *handles,
                                             app_self_test_component_t component,
                                             const char *name,
                                             app_self_test_fn_t fn);

static esp_err_t app_self_test_ads1115(app_device_handles_t *handles, app_self_test_entry_t *entry);
static esp_err_t app_self_test_bme280(app_device_handles_t *handles, app_self_test_entry_t *entry);
static esp_err_t app_self_test_veml7700(app_device_handles_t *handles, app_self_test_entry_t *entry);
static esp_err_t app_self_test_ds3231(app_device_handles_t *handles, app_self_test_entry_t *entry);

esp_err_t app_self_test_run(app_device_handles_t *handles)
{
    if (handles == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    app_self_test_reset();

    esp_err_t overall = ESP_OK;

    overall |= app_self_test_run_component(handles,
                                           APP_SELF_TEST_COMPONENT_ADS1115,
                                           "ADS1115",
                                           app_self_test_ads1115);
    overall |= app_self_test_run_component(handles,
                                           APP_SELF_TEST_COMPONENT_BME280,
                                           "BME280",
                                           app_self_test_bme280);
    overall |= app_self_test_run_component(handles,
                                           APP_SELF_TEST_COMPONENT_VEML7700,
                                           "VEML7700",
                                           app_self_test_veml7700);
    overall |= app_self_test_run_component(handles,
                                           APP_SELF_TEST_COMPONENT_DS3231,
                                           "DS3231",
                                           app_self_test_ds3231);

    return (overall == ESP_OK) ? ESP_OK : ESP_FAIL;
}

const app_self_test_results_t *app_self_test_get_results(void)
{
    return &s_results;
}

void app_self_test_log_summary(void)
{
    const app_self_test_results_t *results = app_self_test_get_results();

    ESP_LOGI(TAG, "Self-test executed %u checks (%u failures)",
             (unsigned)results->total_executed,
             (unsigned)results->total_failures);

    for (size_t i = 0; i < APP_SELF_TEST_COMPONENT_COUNT; ++i) {
        const app_self_test_entry_t *entry = &results->entries[i];
        if (!entry->executed) {
            continue;
        }

        const char *status = (entry->result == ESP_OK) ? "PASS" : "FAIL";
        ESP_LOGI(TAG, "  %-8s : %s%s%s",
                 entry->name != NULL ? entry->name : "(unknown)",
                 status,
                 (entry->detail[0] != '\0') ? " - " : "",
                 entry->detail);
    }
}

static void app_self_test_reset(void)
{
    memset(&s_results, 0, sizeof(s_results));
    static const char *names[APP_SELF_TEST_COMPONENT_COUNT] = {
        [APP_SELF_TEST_COMPONENT_ADS1115] = "ADS1115",
        [APP_SELF_TEST_COMPONENT_BME280] = "BME280",
        [APP_SELF_TEST_COMPONENT_VEML7700] = "VEML7700",
        [APP_SELF_TEST_COMPONENT_DS3231] = "DS3231",
    };

    for (size_t i = 0; i < APP_SELF_TEST_COMPONENT_COUNT; ++i) {
        s_results.entries[i].name = names[i];
        s_results.entries[i].detail[0] = '\0';
        s_results.entries[i].executed = false;
        s_results.entries[i].result = ESP_ERR_INVALID_STATE;
    }
}

static void app_self_test_record(app_self_test_component_t component,
                                 const char *name,
                                 esp_err_t result)
{
    if (component >= APP_SELF_TEST_COMPONENT_COUNT) {
        return;
    }

    app_self_test_entry_t *entry = &s_results.entries[component];
    entry->executed = true;
    entry->result = result;
    if (name != NULL) {
        entry->name = name;
    }
    s_results.total_executed++;
    if (result != ESP_OK) {
        s_results.total_failures++;
    }
}

static esp_err_t app_self_test_run_component(app_device_handles_t *handles,
                                             app_self_test_component_t component,
                                             const char *name,
                                             app_self_test_fn_t fn)
{
    if (component >= APP_SELF_TEST_COMPONENT_COUNT || fn == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    app_self_test_entry_t *entry = &s_results.entries[component];

    esp_err_t err = fn(handles, entry);
    app_self_test_record(component, name, err);
    return err;
}

static esp_err_t app_self_test_ads1115(app_device_handles_t *handles, app_self_test_entry_t *entry)
{
    if (handles->ads1115 == NULL) {
        snprintf(entry->detail, sizeof(entry->detail), "handle missing");
        return ESP_ERR_INVALID_STATE;
    }

    bool powered = false;
    esp_err_t err = ads1115_power_on(handles);
    if (err != ESP_OK) {
        snprintf(entry->detail, sizeof(entry->detail), "power on failed: %s", esp_err_to_name(err));
        return err;
    }
    powered = true;

    vTaskDelay(pdMS_TO_TICKS(5));

    ads1115_settings_t settings;
    ads1115_get_default_settings(&settings);
    settings.pga = ADS1115_PGA_FSR_4_096V;

    err = ads1115_configure(handles->ads1115, &settings);
    if (err != ESP_OK) {
        snprintf(entry->detail, sizeof(entry->detail), "configure failed: %s", esp_err_to_name(err));
        goto cleanup;
    }

    err = ads1115_start_single_shot(handles->ads1115, ADS1115_MUX_SINGLE_AIN1);
    if (err != ESP_OK) {
        snprintf(entry->detail, sizeof(entry->detail), "start failed: %s", esp_err_to_name(err));
        goto cleanup;
    }

    bool ready = false;
    const TickType_t poll_delay = pdMS_TO_TICKS(1);
    const int max_attempts = 100;

    for (int attempt = 0; attempt < max_attempts; ++attempt) {
        err = ads1115_get_conversion_state(handles->ads1115, &ready);
        if (err != ESP_OK) {
            snprintf(entry->detail, sizeof(entry->detail), "status failed: %s", esp_err_to_name(err));
            goto cleanup;
        }
        if (ready) {
            break;
        }
        vTaskDelay(poll_delay);
    }

    if (!ready) {
        snprintf(entry->detail, sizeof(entry->detail), "conversion timeout");
        err = ESP_ERR_TIMEOUT;
        goto cleanup;
    }

    int16_t raw = 0;
    err = ads1115_read_conversion(handles->ads1115, &raw);
    if (err != ESP_OK) {
        snprintf(entry->detail, sizeof(entry->detail), "read failed: %s", esp_err_to_name(err));
        goto cleanup;
    }

    const int32_t millivolts = (int32_t)raw * 4096 / 32768;
    const int32_t volts_whole = millivolts / 1000;
    const int32_t volts_frac = abs(millivolts % 1000);
    snprintf(entry->detail,
             sizeof(entry->detail),
             "raw=%d, %ld mV (~%ld.%03ld V)",
             (int)raw,
             (long)millivolts,
             (long)volts_whole,
             (long)volts_frac);

cleanup:
    if (powered) {
        esp_err_t power_err = ads1115_power_off(handles);
        if (power_err != ESP_OK) {
            ESP_LOGW(TAG, "ADS1115 power-off issue: %s", esp_err_to_name(power_err));
        }
    }

    return err;
}

static esp_err_t app_self_test_bme280(app_device_handles_t *handles, app_self_test_entry_t *entry)
{
    if (handles->bme280 == NULL) {
        snprintf(entry->detail, sizeof(entry->detail), "handle missing");
        return ESP_ERR_INVALID_STATE;
    }

    bool powered = false;
    esp_err_t err = bme280_power_on(handles);
    if (err != ESP_OK) {
        snprintf(entry->detail, sizeof(entry->detail), "power on failed: %s", esp_err_to_name(err));
        return err;
    }
    powered = true;

    vTaskDelay(pdMS_TO_TICKS(10));

    err = bme280_set_mode(handles->bme280, BME280_MODE_FORCED);
    if (err != ESP_OK) {
        snprintf(entry->detail, sizeof(entry->detail), "mode set failed: %s", esp_err_to_name(err));
        goto cleanup;
    }

    bool sampling = true;
    const TickType_t poll_delay = pdMS_TO_TICKS(5);
    const int max_attempts = 20;

    for (int attempt = 0; attempt < max_attempts; ++attempt) {
        err = bme280_is_sampling(handles->bme280, &sampling);
        if (err != ESP_OK) {
            snprintf(entry->detail, sizeof(entry->detail), "status failed: %s", esp_err_to_name(err));
            goto cleanup;
        }
        if (!sampling) {
            break;
        }
        vTaskDelay(poll_delay);
    }

    if (sampling) {
        snprintf(entry->detail, sizeof(entry->detail), "measurement timeout");
        err = ESP_ERR_TIMEOUT;
        goto cleanup;
    }

    int32_t temperature = 0;
    uint32_t pressure = 0;
    uint32_t humidity = 0;
    err = bme280_read_raw(handles->bme280, &temperature, &pressure, &humidity);
    if (err != ESP_OK) {
        snprintf(entry->detail, sizeof(entry->detail), "read failed: %s", esp_err_to_name(err));
        goto cleanup;
    }

    const int32_t temp_centi = temperature;
    const int32_t temp_whole = temp_centi / 100;
    const int32_t temp_frac = abs(temp_centi % 100);

    const uint32_t pressure_pa = (pressure + 128u) / 256u;
    const uint32_t pressure_whole = pressure_pa / 100u;
    const uint32_t pressure_frac = pressure_pa % 100u;

    const uint32_t humidity_centi = (humidity * 100u + 512u) / 1024u;
    const uint32_t humidity_whole = humidity_centi / 100u;
    const uint32_t humidity_frac = humidity_centi % 100u;

    snprintf(entry->detail,
             sizeof(entry->detail),
             "raw T=%ld, raw P=%lu, raw H=%lu | %ld.%02ld°C, %lu.%02lu hPa, %lu.%02lu%%",
             (long)temperature,
             (unsigned long)pressure,
             (unsigned long)humidity,
             (long)temp_whole,
             (long)temp_frac,
             (unsigned long)pressure_whole,
             (unsigned long)pressure_frac,
             (unsigned long)humidity_whole,
             (unsigned long)humidity_frac);

    (void)bme280_set_mode(handles->bme280, BME280_MODE_SLEEP);

cleanup:
    if (powered) {
        esp_err_t power_err = bme280_power_off(handles);
        if (power_err != ESP_OK) {
            ESP_LOGW(TAG, "BME280 power-off issue: %s", esp_err_to_name(power_err));
        }
    }

    return err;
}

static esp_err_t app_self_test_veml7700(app_device_handles_t *handles, app_self_test_entry_t *entry)
{
    if (handles->veml7700 == NULL) {
        snprintf(entry->detail, sizeof(entry->detail), "handle missing");
        return ESP_ERR_INVALID_STATE;
    }

    bool connected = false;
    bool powered = false;

    esp_err_t err = veml7700_connect(handles->veml7700);
    if (err != ESP_OK) {
        snprintf(entry->detail, sizeof(entry->detail), "connect failed: %s", esp_err_to_name(err));
        return err;
    }
    connected = true;

    err = veml7700_power_on(handles->veml7700);
    if (err != ESP_OK) {
        snprintf(entry->detail, sizeof(entry->detail), "power on failed: %s", esp_err_to_name(err));
        goto cleanup;
    }
    powered = true;

    vTaskDelay(pdMS_TO_TICKS(125));

    uint16_t als_raw = 0;
    err = veml7700_read_als_raw(handles->veml7700, &als_raw);
    if (err != ESP_OK) {
        snprintf(entry->detail, sizeof(entry->detail), "read failed: %s", esp_err_to_name(err));
        goto cleanup;
    }

    const uint32_t lux_scaled = (uint32_t)als_raw * 576u;
    const uint32_t lux_whole = lux_scaled / 10000u;
    const uint32_t lux_frac = lux_scaled % 10000u;

    snprintf(entry->detail,
             sizeof(entry->detail),
             "ALS=%u (~%lu.%04lu lux)",
             (unsigned)als_raw,
             (unsigned long)lux_whole,
             (unsigned long)lux_frac);

cleanup:
    if (powered) {
        esp_err_t power_err = veml7700_power_off(handles->veml7700);
        if (power_err != ESP_OK) {
            ESP_LOGW(TAG, "VEML7700 power-off issue: %s", esp_err_to_name(power_err));
        }
    }
    if (connected) {
        esp_err_t disconnect_err = veml7700_disconnect(handles->veml7700);
        if (disconnect_err != ESP_OK) {
            ESP_LOGW(TAG, "VEML7700 disconnect issue: %s", esp_err_to_name(disconnect_err));
        }
    }

    return err;
}

static esp_err_t app_self_test_ds3231(app_device_handles_t *handles, app_self_test_entry_t *entry)
{
    if (handles->ds3231 == NULL) {
        snprintf(entry->detail, sizeof(entry->detail), "handle missing");
        return ESP_ERR_INVALID_STATE;
    }

    ds3231_datetime_t rtc_time = {0};
    esp_err_t err = ds3231_get_datetime(handles->ds3231, &rtc_time);
    if (err != ESP_OK) {
        snprintf(entry->detail, sizeof(entry->detail), "read failed: %s", esp_err_to_name(err));
        return err;
    }

    uint8_t hours24 = rtc_time.hours;
    if (rtc_time.use_12h_format) {
        hours24 %= 12u;
        if (rtc_time.is_pm) {
            hours24 = (uint8_t)((hours24 + 12u) % 24u);
        }
        if (!rtc_time.is_pm && rtc_time.hours == 12u) {
            hours24 = 0u;
        }
    }

    uint16_t full_year = (uint16_t)(2000u + rtc_time.year + (rtc_time.century ? 100u : 0u));

    snprintf(entry->detail, sizeof(entry->detail),
             "%04u-%02u-%02u %02u:%02u:%02u",
             (unsigned)full_year,
             (unsigned)rtc_time.month,
             (unsigned)rtc_time.day,
             (unsigned)hours24,
             (unsigned)rtc_time.minutes,
             (unsigned)rtc_time.seconds);

    return ESP_OK;
}
