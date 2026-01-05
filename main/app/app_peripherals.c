#include "app_peripherals.h"

#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>
#include <stdio.h>

#include "app_devices.h"
#include "ads1115.h"
#include "bme280.h"
#include "bq25798.h"
#include "app_littlefs.h"
#include "app_nvs.h"
#include "ds3231.h"
#include "gps_uart.h"
#include "gps_daily_task.h"
#include "i2c_handler.h"
#include "mcp23017.h"
#include "interrupt_dispatcher.h"
#include "node_sync_store.h"
#include "node_distance_map.h"
#include "tca9548a.h"
#include "veml7700.h"
#include "sx126x.h"
#include "sx126x_driver_version.h"
#include "sx126x_hal_esp32.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"

static const char *TAG = "app_peripherals";

#define SX126X_REG_VERSION_ADDR 0x0918

static esp_err_t sx126x_expect_ok(const char *action, sx126x_status_t status)
{
    if (status == SX126X_STATUS_OK) {
        return ESP_OK;
    }

    ESP_LOGE(TAG, "SX126x %s failed (status=%d)", action, (int)status);
    return ESP_FAIL;
}

static esp_err_t init_sx126x(app_device_handles_t *handles)
{
    ESP_RETURN_ON_FALSE(handles != NULL, ESP_ERR_INVALID_ARG, TAG, "handles pointer is NULL");
    ESP_RETURN_ON_FALSE(handles->mcp23017 != NULL, ESP_ERR_INVALID_STATE, TAG, "MCP23017 handle missing");

    handles->sx126x_hal_ctx = NULL;

    sx126x_hal_esp32_config_t cfg;
    sx126x_hal_esp32_get_default_config(&cfg);
    cfg.io_expander = handles->mcp23017;

    sx126x_hal_esp32_ctx_t *hal_ctx = NULL;
    bool rxe_enabled = false;
    esp_err_t err = sx126x_hal_esp32_init(&cfg, &hal_ctx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SX126x HAL init failed: %s", esp_err_to_name(err));
        return err;
    }

    err = sx126x_expect_ok("reset", sx126x_reset(hal_ctx));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("wakeup", sx126x_wakeup(hal_ctx));
    if (err != ESP_OK) {
        goto fail;
    }

    uint8_t silicon_version = 0;
    const sx126x_status_t read_status = sx126x_read_register(hal_ctx, SX126X_REG_VERSION_ADDR, &silicon_version, 1);
    if (read_status == SX126X_STATUS_OK) {
        const char *driver_version = sx126x_driver_version_get_version_string();
        ESP_LOGI(TAG, "SX126x silicon version 0x%02X (driver %s)", (unsigned)silicon_version, driver_version);
    } else {
        ESP_LOGW(TAG, "Failed to read SX126x silicon version register (status=%d)", (int)read_status);
    }

    err = sx126x_expect_ok("set_reg_mode", sx126x_set_reg_mode(hal_ctx, SX126X_REG_MODE_DCDC));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("clear_device_errors", sx126x_clear_device_errors(hal_ctx));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("set_standby_xosc", sx126x_set_standby(hal_ctx, SX126X_STANDBY_CFG_XOSC));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("set_dio2_rf_switch_ctrl", sx126x_set_dio2_as_rf_sw_ctrl(hal_ctx, true));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("calibrate_all", sx126x_cal(hal_ctx, SX126X_CAL_ALL));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("calibrate_image", sx126x_cal_img_in_mhz(hal_ctx, 865U, 868U));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("clear_device_errors", sx126x_clear_device_errors(hal_ctx));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("set_rx_tx_fallback_mode", sx126x_set_rx_tx_fallback_mode(hal_ctx, SX126X_FALLBACK_STDBY_RC));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("set_pkt_type", sx126x_set_pkt_type(hal_ctx, SX126X_PKT_TYPE_LORA));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("set_rf_freq", sx126x_set_rf_freq(hal_ctx, 867000000UL));
    if (err != ESP_OK) {
        goto fail;
    }

    const sx126x_pa_cfg_params_t pa_cfg = {
        .pa_duty_cycle = 0x04,
        .hp_max = 0x07,
        .device_sel = 0x01,
        .pa_lut = 0x01,
    };

    err = sx126x_expect_ok("set_pa_cfg", sx126x_set_pa_cfg(hal_ctx, &pa_cfg));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("set_tx_params", sx126x_set_tx_params(hal_ctx, 14, SX126X_RAMP_200_US));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("set_buffer_base_address", sx126x_set_buffer_base_address(hal_ctx, 0x00, 0x80));
    if (err != ESP_OK) {
        goto fail;
    }

    const sx126x_lora_sf_t sf = SX126X_LORA_SF11;
    const sx126x_lora_bw_t bw = SX126X_LORA_BW_125;

    const uint32_t bw_hz = sx126x_get_lora_bw_in_hz(bw);
    if (bw_hz == 0U) {
        ESP_LOGE(TAG, "SX126x reported zero bandwidth for configuration");
        err = ESP_ERR_INVALID_RESPONSE;
        goto fail;
    }
    const uint32_t symbol_time_us = (1UL << sf) * 1000000UL / bw_hz;
    const uint8_t ldro = (symbol_time_us >= 16000UL) ? 1U : 0U;

    const sx126x_mod_params_lora_t mod_params = {
        .sf = sf,
        .bw = bw,
        .cr = SX126X_LORA_CR_4_5,
        .ldro = ldro,
    };

    err = sx126x_expect_ok("set_lora_mod_params", sx126x_set_lora_mod_params(hal_ctx, &mod_params));
    if (err != ESP_OK) {
        goto fail;
    }

    const sx126x_pkt_params_lora_t pkt_params = {
        .preamble_len_in_symb = 12,
        .header_type = SX126X_LORA_PKT_EXPLICIT,
        .pld_len_in_bytes = 15,
        .crc_is_on = true,
        .invert_iq_is_on = false,
    };

    err = sx126x_expect_ok("set_lora_pkt_params", sx126x_set_lora_pkt_params(hal_ctx, &pkt_params));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("set_lora_sync_word", sx126x_set_lora_sync_word(hal_ctx, 0x12));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("set_dio_irq_params",
                           sx126x_set_dio_irq_params(hal_ctx,
                                                     SX126X_IRQ_RX_DONE,
                                                     SX126X_IRQ_RX_DONE,
                                                     SX126X_IRQ_NONE,
                                                     SX126X_IRQ_NONE));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("clear_irq_status", sx126x_clear_irq_status(hal_ctx, SX126X_IRQ_ALL));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("set_standby_rc", sx126x_set_standby(hal_ctx, SX126X_STANDBY_CFG_RC));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_expect_ok("set_rf_freq", sx126x_set_rf_freq(hal_ctx, 867000000UL));
    if (err != ESP_OK) {
        goto fail;
    }

    err = sx126x_hal_esp32_set_rxe(hal_ctx, true);
    if (err != ESP_OK) {
        goto fail;
    }
    rxe_enabled = true;

    err = sx126x_expect_ok("set_rx_continuous", sx126x_set_rx_with_timeout_in_rtc_step(hal_ctx, SX126X_RX_CONTINUOUS));
    if (err != ESP_OK) {
        (void)sx126x_hal_esp32_set_rxe(hal_ctx, false);
        rxe_enabled = false;
        goto fail;
    }

    sx126x_errors_mask_t device_errors = 0;
    const sx126x_status_t errors_status = sx126x_get_device_errors(hal_ctx, &device_errors);
    if (errors_status != SX126X_STATUS_OK) {
        ESP_LOGW(TAG, "Failed to read SX126x device errors (status=%d)", (int)errors_status);
    } else if (device_errors != 0U) {
        ESP_LOGW(TAG, "SX126x reported device error mask 0x%04X", (unsigned)device_errors);
        (void)sx126x_clear_device_errors(hal_ctx);
    }

    handles->sx126x_hal_ctx = hal_ctx;
    ESP_LOGI(TAG, "SX126x listening at 867 MHz (SF7, CR4/5, BW 125 kHz, sync 0x3444)");
    return ESP_OK;

fail:
    if (rxe_enabled) {
        (void)sx126x_hal_esp32_set_rxe(hal_ctx, false);
    }
    sx126x_hal_esp32_deinit(hal_ctx);
    return err;

}

static esp_err_t init_gps_uart(app_device_handles_t *handles)
{
    ESP_RETURN_ON_FALSE(handles != NULL, ESP_ERR_INVALID_ARG, TAG, "handles pointer is NULL");

    // gps_uart_config_t cfg;
    // gps_uart_get_default_config(&cfg);

    // gps_uart_handle_t gps_handle = NULL;
    // esp_err_t err = gps_uart_start(&cfg, handles, &gps_handle);
    // if (err != ESP_OK) {
    //     ESP_LOGE(TAG, "Failed to start GPS UART: %s", esp_err_to_name(err));
    //     return err;
    // }

    esp_err_t power_err = gps_uart_shut_off();
    if (power_err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to leave GPS powered off: %s", esp_err_to_name(power_err));
    } else {
        ESP_LOGI(TAG, "GPS initialised with power disabled");
    }

    return ESP_OK;
}

static esp_err_t init_i2c_bus(void)
{
    i2c_handler_config_t cfg;
    i2c_handler_get_config_defaults(&cfg);

    esp_err_t err = i2c_handler_init(&cfg);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "I2C bus initialised on port %d", (int)i2c_handler_get_port());
    } else {
        ESP_LOGE(TAG, "Failed to init I2C bus: %s", esp_err_to_name(err));
    }

    return err;
}

static esp_err_t init_littlefs(void)
{
    app_littlefs_mount_config_t cfg;
    app_littlefs_get_default_mount_config(&cfg);

    esp_err_t err = app_littlefs_mount(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to mount LittleFS: %s", esp_err_to_name(err));
        return err;
    }

    size_t total_bytes = 0;
    size_t used_bytes = 0;
    err = app_littlefs_get_usage(&total_bytes, &used_bytes);
    if (err == ESP_OK) {
        if (total_bytes > 0U) {
            const size_t free_bytes = (total_bytes > used_bytes) ? (total_bytes - used_bytes) : 0U;
            ESP_LOGI(TAG,
                     "LittleFS ready at %s (%u KiB total, %u KiB used, %u KiB free)",
                     APP_LITTLEFS_BASE_PATH,
                     (unsigned)(total_bytes / 1024U),
                     (unsigned)(used_bytes / 1024U),
                     (unsigned)(free_bytes / 1024U));
        } else {
            ESP_LOGI(TAG,
                     "LittleFS ready at %s (total=%u bytes used=%u bytes)",
                     APP_LITTLEFS_BASE_PATH,
                     (unsigned)total_bytes,
                     (unsigned)used_bytes);
        }
    } else {
        ESP_LOGW(TAG, "Failed to query LittleFS usage: %s", esp_err_to_name(err));
    }

        esp_err_t hello_err = app_littlefs_read_text_file_exact("hello.txt", "Hello, World!");
        if (hello_err == ESP_OK) {
            ESP_LOGI(TAG, "LittleFS demo file hello.txt contains expected text");
        } else if (hello_err == ESP_ERR_NOT_FOUND) {
            ESP_LOGW(TAG, "LittleFS demo file hello.txt not found");
        } else if (hello_err == ESP_ERR_INVALID_RESPONSE) {
            ESP_LOGW(TAG, "LittleFS demo file hello.txt did not match expected content");
        } else {
            ESP_LOGW(TAG, "Failed to read LittleFS demo file: %s", esp_err_to_name(hello_err));
        }

    return ESP_OK;
}

static esp_err_t init_i2c_mux(app_device_handles_t *handles)
{
    ESP_RETURN_ON_FALSE(handles != NULL, ESP_ERR_INVALID_ARG, TAG, "handles pointer is NULL");

    tca9548a_config_t cfg;
    tca9548a_get_default_config(&cfg);

    tca9548a_handle_t mux = NULL;
    esp_err_t err = tca9548a_init(&cfg, &mux);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialise TCA9548A: %s", esp_err_to_name(err));
        return err;
    }

    handles->tca9548a = mux;

    return ESP_OK;
}

static esp_err_t init_ds3231(app_device_handles_t *handles)
{
    ESP_RETURN_ON_FALSE(handles != NULL, ESP_ERR_INVALID_ARG, TAG, "handles pointer is NULL");

    if (handles->tca9548a == NULL) {
        ESP_LOGE(TAG, "Cannot init DS3231 without I2C mux handle");
        return ESP_ERR_INVALID_STATE;
    }

    ds3231_config_t cfg;
    ds3231_get_default_config(&cfg);
    cfg.mux = handles->tca9548a;
    cfg.mux_channel = APP_TCA9548A_CHANNEL_DS3231;
    cfg.keep_channel_enabled = true;

    ds3231_handle_t rtc = NULL;
    esp_err_t err = ds3231_init(&cfg, &rtc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialise DS3231: %s", esp_err_to_name(err));
        return err;
    }

    handles->ds3231 = rtc;
    return ESP_OK;
}

static esp_err_t init_veml7700(app_device_handles_t *handles)
{
    ESP_RETURN_ON_FALSE(handles != NULL, ESP_ERR_INVALID_ARG, TAG, "handles pointer is NULL");

    if (handles->tca9548a == NULL) {
        ESP_LOGE(TAG, "Cannot init VEML7700 without I2C mux handle");
        return ESP_ERR_INVALID_STATE;
    }

    veml7700_config_t cfg;
    veml7700_get_default_config(&cfg);
    cfg.mux = handles->tca9548a;
    cfg.mux_channel = APP_TCA9548A_CHANNEL_VEML7700;

    veml7700_handle_t sensor = NULL;
    esp_err_t err = veml7700_init(&cfg, &sensor);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialise VEML7700: %s", esp_err_to_name(err));
        return err;
    }

    handles->veml7700 = sensor;
    return ESP_OK;
}

static esp_err_t init_ads1115(app_device_handles_t *handles)
{
    ESP_RETURN_ON_FALSE(handles != NULL, ESP_ERR_INVALID_ARG, TAG, "handles pointer is NULL");

    if (handles->tca9548a == NULL) {
        ESP_LOGE(TAG, "Cannot init ADS1115 without I2C mux handle");
        return ESP_ERR_INVALID_STATE;
    }

    if (handles->mcp23017 == NULL) {
        ESP_LOGE(TAG, "Cannot init ADS1115 without MCP23017 handle");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = ads1115_power_on(handles);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to power on ADS1115: %s", esp_err_to_name(err));
        return err;
    }

    vTaskDelay(pdMS_TO_TICKS(5));

    ads1115_config_t cfg;
    ads1115_get_default_config(&cfg);
    cfg.i2c_address = ADS1115_I2C_ADDRESS;
    cfg.mux = handles->tca9548a;
    cfg.mux_channel = APP_TCA9548A_CHANNEL_ADS1115;
    cfg.keep_channel_enabled = false;

    ads1115_handle_t adc = NULL;
    err = ads1115_init(&cfg, &adc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialise ADS1115: %s", esp_err_to_name(err));
        (void)ads1115_power_off(handles);
        return err;
    }

    handles->ads1115 = adc;
    ESP_LOGI(TAG, "ADS1115 initialised at address 0x%02X", cfg.i2c_address);
    return ESP_OK;
}

static esp_err_t init_bme280(app_device_handles_t *handles)
{
    ESP_RETURN_ON_FALSE(handles != NULL, ESP_ERR_INVALID_ARG, TAG, "handles pointer is NULL");

    if (handles->tca9548a == NULL) {
        ESP_LOGE(TAG, "Cannot init BME280 without I2C mux handle");
        return ESP_ERR_INVALID_STATE;
    }

    if (handles->mcp23017 == NULL) {
        ESP_LOGE(TAG, "Cannot init BME280 without MCP23017 handle");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = bme280_power_on(handles);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to power on BME280: %s", esp_err_to_name(err));
        return err;
    }

    vTaskDelay(pdMS_TO_TICKS(10));

    bme280_config_t cfg;
    bme280_get_default_config(&cfg);
    cfg.i2c_address = BME280_I2C_ADDRESS;
    cfg.mux = handles->tca9548a;
    cfg.mux_channel = APP_TCA9548A_CHANNEL_BME280;
    cfg.keep_channel_enabled = false;

    bme280_handle_t sensor = NULL;
    err = bme280_init(&cfg, &sensor);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialise BME280: %s", esp_err_to_name(err));
        (void)bme280_power_off(handles);
        return err;
    }

    handles->bme280 = sensor;
    ESP_LOGI(TAG, "BME280 initialised at address 0x%02X", cfg.i2c_address);
    return ESP_OK;
}

static esp_err_t init_charger(void)
{
    bq25798_config_t cfg;
    bq25798_get_default_config(&cfg);

    esp_err_t err = bq25798_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "BQ25798 init failed: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "BQ25798 watchdog period %lu ms", (unsigned long)bq25798_get_watchdog_period_ms());

    esp_err_t adc_err = bq25798_set_adc_enabled(true);
    if (adc_err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable BQ25798 ADC: %s", esp_err_to_name(adc_err));
        return adc_err;
    }

    esp_err_t ico_err = bq25798_set_ico_enabled(true);
    if (ico_err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable ICO: %s", esp_err_to_name(ico_err));
        return ico_err;
    }

    ico_err = bq25798_force_ico();
    if (ico_err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to trigger ICO: %s", esp_err_to_name(ico_err));
        return ico_err;
    }

    return ESP_OK;
}

static esp_err_t init_expander(app_device_handles_t *handles)
{
    mcp23017_config_t cfg;
    mcp23017_get_default_config(&cfg);

    const uint16_t gps_output_mask = MCP23017_PIN_GPB(4);
    const uint16_t bme_output_mask = BME280_POWER_GPIO_MASK;
    const uint16_t ads_output_mask = ADS1115_POWER_GPIO_MASK;
    cfg.direction_mask &= (uint16_t)~(gps_output_mask | bme_output_mask | ads_output_mask);

    mcp23017_handle_t handle = NULL;
    esp_err_t err = mcp23017_init(&cfg, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialise MCP23017: %s", esp_err_to_name(err));
        return err;
    }

    handles->mcp23017 = handle;

    esp_err_t power_err = bme280_power_off(handles);
    if (power_err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to leave BME280 powered off: %s", esp_err_to_name(power_err));
    }

    power_err = ads1115_power_off(handles);
    if (power_err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to leave ADS1115 powered off: %s", esp_err_to_name(power_err));
    }

    return ESP_OK;
}

static esp_err_t configure_mcp23017_interrupts(app_device_handles_t *handles)
{
    ESP_RETURN_ON_FALSE(handles != NULL, ESP_ERR_INVALID_ARG, TAG, "handles pointer is NULL");
    ESP_RETURN_ON_FALSE(handles->mcp23017 != NULL, ESP_ERR_INVALID_STATE, TAG, "MCP23017 handle missing");

    const uint16_t porta_mask = MCP23017_PIN_GPA(0) |
                                MCP23017_PIN_GPA(1) |
                                MCP23017_PIN_GPA(2) |
                                MCP23017_PIN_GPA(3) |
                                MCP23017_PIN_GPA(4);

    esp_err_t err = mcp23017_interrupt_init(handles->mcp23017,
                                            false,   /* mirror */
                                            true,    /* open-drain for active-low INT lines */
                                            false);  /* active-high */
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialise MCP23017 interrupts: %s", esp_err_to_name(err));
        return err;
    }

    err = mcp23017_interrupt_configure_pins(handles->mcp23017,
                                            porta_mask,
                                            MCP23017_INTERRUPT_MODE_CHANGE,
                                            0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable MCP23017 port A interrupts: %s", esp_err_to_name(err));
        return err;
    }

    (void)mcp23017_read_interrupt_capture(handles->mcp23017, &handles->last_mcp23017_int.captured);
    handles->last_mcp23017_int.flags = 0;

    ESP_LOGI(TAG, "MCP23017 port A interrupts armed (mask 0x%04X)", (unsigned)porta_mask);
    return ESP_OK;
}

esp_err_t app_peripherals_init(app_device_handles_t *handles)
{
    ESP_RETURN_ON_FALSE(handles != NULL, ESP_ERR_INVALID_ARG, TAG, "handles pointer is NULL");

    esp_err_t err = init_i2c_bus();
    if (err != ESP_OK) {
        return err;
    }

    err = init_charger();
    if (err != ESP_OK) {
        return err;
    }

    err = app_nvs_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS init failed: %s", esp_err_to_name(err));
        return err;
    }

    app_nvs_location_t stored_location;
    bool has_location = false;
    esp_err_t load_err = app_nvs_load_location(&stored_location, &has_location);
    if (load_err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to load stored location: %s", esp_err_to_name(load_err));
    } else if (has_location) {
        const bool timestamp_valid = stored_location.timestamp.tm_year > 0;
    char timestamp_buf[48];
        const char *timestamp_str = "unset";

        if (timestamp_valid) {
            const int year = stored_location.timestamp.tm_year + 1900;
            const int month = stored_location.timestamp.tm_mon + 1;
            const int day = stored_location.timestamp.tm_mday;
            const int hour = stored_location.timestamp.tm_hour;
            const int minute = stored_location.timestamp.tm_min;
            const int second = stored_location.timestamp.tm_sec;

            (void)snprintf(timestamp_buf,
                           sizeof(timestamp_buf),
                           "%04d-%02d-%02d %02d:%02d:%02d",
                           year, month, day, hour, minute, second);
            timestamp_str = timestamp_buf;
        }

        ESP_LOGI(TAG,
                 "Stored location: lat=%.6f lon=%.6f speed=%.2fkt course=%.2fdeg last_update_ms=%" PRIu64 " timestamp=%s",
                 stored_location.latitude_deg,
                 stored_location.longitude_deg,
                 stored_location.speed_knots,
                 stored_location.course_deg,
                 (uint64_t)stored_location.last_update_ms,
                 timestamp_str);
    } else {
        ESP_LOGI(TAG, "No stored location found in NVS");
    }

    err = init_littlefs();
    if (err != ESP_OK) {
        return err;
    }

    err = node_sync_store_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Sync store init failed: %s", esp_err_to_name(err));
        return err;
    }

    err = node_distance_map_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Distance map init failed: %s", esp_err_to_name(err));
        return err;
    }

    err = init_i2c_mux(handles);
    if (err != ESP_OK) {
        return err;
    }

    err = init_ds3231(handles);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "DS3231 initialisation incomplete: %s", esp_err_to_name(err));
    }

    err = init_veml7700(handles);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "VEML7700 initialisation incomplete: %s", esp_err_to_name(err));
    }

    err = init_expander(handles);
    if (err != ESP_OK) {
        return err;
    }

    err = init_sx126x(handles);
    if (err != ESP_OK) {
        return err;
    }

    err = init_ads1115(handles);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "ADS1115 initialisation incomplete: %s", esp_err_to_name(err));
    }

    err = init_bme280(handles);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "BME280 initialisation incomplete: %s", esp_err_to_name(err));
    }
    // shut off after init
    esp_err_t power_err = bme280_power_off(handles);
    if (power_err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to power off BME280 after startup test: %s", esp_err_to_name(power_err));
    } else {
        ESP_LOGI(TAG, "BME280 powered down after startup test");
    }

    if (handles->ads1115 != NULL) {
        power_err = ads1115_power_off(handles);
        if (power_err != ESP_OK) {
            ESP_LOGW(TAG, "Failed to power off ADS1115 after startup test: %s", esp_err_to_name(power_err));
        } else {
            ESP_LOGI(TAG, "ADS1115 powered down after startup test");
        }
    }

    err = configure_mcp23017_interrupts(handles);
    if (err != ESP_OK) {
        return err;
    }

    err = init_gps_uart(handles);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "GPS UART initialisation incomplete: %s", esp_err_to_name(err));
    }

    err = interrupt_dispatcher_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Interrupt dispatcher init failed: %s", esp_err_to_name(err));
        return err;
    }

    err = gps_daily_task_start();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to start GPS daily task: %s", esp_err_to_name(err));
    }

    return ESP_OK;
}
