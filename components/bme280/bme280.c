#include "bme280.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#include "app_devices.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_handler.h"

#define BME280_REG_PRESS_MSB   0xF7
#define BME280_REG_PRESS_LSB   0xF8
#define BME280_REG_PRESS_XLSB  0xF9
#define BME280_REG_TEMP_MSB    0xFA
#define BME280_REG_TEMP_LSB    0xFB
#define BME280_REG_TEMP_XLSB   0xFC
#define BME280_REG_HUM_MSB     0xFD
#define BME280_REG_HUM_LSB     0xFE
#define BME280_REG_CONFIG      0xF5
#define BME280_REG_CTRL_MEAS   0xF4
#define BME280_REG_STATUS      0xF3
#define BME280_REG_CTRL_HUM    0xF2
#define BME280_REG_RESET       0xE0
#define BME280_REG_CHIP_ID     0xD0
#define BME280_REG_CALIB_START 0x88
#define BME280_REG_CALIB_HUM   0xE1

#define BME280_RESET_CMD       0xB6

#define BME280_CHIP_ID         0x60
#define BMP280_CHIP_ID_0       0x56
#define BMP280_CHIP_ID_1       0x57
#define BMP280_CHIP_ID_2       0x58

typedef struct {
    uint16_t dig_T1;
    int16_t dig_T2;
    int16_t dig_T3;
    uint16_t dig_P1;
    int16_t dig_P2;
    int16_t dig_P3;
    int16_t dig_P4;
    int16_t dig_P5;
    int16_t dig_P6;
    int16_t dig_P7;
    int16_t dig_P8;
    int16_t dig_P9;
    uint8_t dig_H1;
    int16_t dig_H2;
    uint8_t dig_H3;
    int16_t dig_H4;
    int16_t dig_H5;
    int8_t dig_H6;
} bme280_calibration_data_t;

struct bme280_context {
    bme280_config_t cfg;
    bme280_settings_t settings;
    bme280_calibration_data_t calib;
    int32_t t_fine;
    uint8_t chip_id;
    bme280_mode_t mode;
    bool channel_enabled;
    bool has_humidity;
};

static const char *TAG = "bme280";

static esp_err_t bme280_connect_internal(bme280_handle_t handle);
static esp_err_t bme280_disconnect_internal(bme280_handle_t handle, bool force);
static esp_err_t bme280_acquire_channel(bme280_handle_t handle, bool *should_release);
static void bme280_release_channel(bme280_handle_t handle, bool should_release);
static esp_err_t bme280_read_bytes(bme280_handle_t handle, uint8_t reg, uint8_t *data, size_t length);
static esp_err_t bme280_write_bytes(bme280_handle_t handle, uint8_t reg, const uint8_t *data, size_t length);
static esp_err_t bme280_read_u8(bme280_handle_t handle, uint8_t reg, uint8_t *value);
static esp_err_t bme280_write_u8(bme280_handle_t handle, uint8_t reg, uint8_t value);
static esp_err_t bme280_probe(bme280_handle_t handle);
static esp_err_t bme280_reset_device(bme280_handle_t handle);
static esp_err_t bme280_read_calibration(bme280_handle_t handle);
static int32_t bme280_compensate_temperature(bme280_handle_t handle, int32_t adc_T);
static uint32_t bme280_compensate_pressure(bme280_handle_t handle, int32_t adc_P);
static uint32_t bme280_compensate_humidity(bme280_handle_t handle, int32_t adc_H);
static esp_err_t bme280_drive_power(mcp23017_handle_t expander, bool enable, bool *changed);

void bme280_get_default_config(bme280_config_t *config)
{
    if (config == NULL) {
        return;
    }

    config->i2c_address = BME280_I2C_ADDRESS;
    config->mux = NULL;
    config->mux_channel = TCA9548A_CHANNEL_0;
    config->keep_channel_enabled = false;
}

void bme280_get_default_settings(bme280_settings_t *settings)
{
    if (settings == NULL) {
        return;
    }

    settings->temperature_oversampling = BME280_OVERSAMPLING_X2;
    settings->pressure_oversampling = BME280_OVERSAMPLING_X16;
    settings->humidity_oversampling = BME280_OVERSAMPLING_X1;
    settings->filter_coefficient = BME280_FILTER_COEFF_4;
    settings->standby_time = BME280_STANDBY_125_MS;
}

esp_err_t bme280_init(const bme280_config_t *config, bme280_handle_t *handle)
{
    ESP_RETURN_ON_FALSE(config != NULL, ESP_ERR_INVALID_ARG, TAG, "config pointer is NULL");
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    if (i2c_handler_get_port() == I2C_NUM_MAX) {
        ESP_LOGE(TAG, "I2C handler not initialised");
        return ESP_ERR_INVALID_STATE;
    }

    bme280_handle_t ctx = calloc(1, sizeof(*ctx));
    if (ctx == NULL) {
        return ESP_ERR_NO_MEM;
    }

    ctx->cfg = *config;
    if (ctx->cfg.i2c_address == 0) {
        ctx->cfg.i2c_address = BME280_I2C_ADDRESS;
    }
    ctx->mode = BME280_MODE_SLEEP;
    ctx->has_humidity = true;
    ctx->channel_enabled = false;
    memset(&ctx->calib, 0, sizeof(ctx->calib));
    memset(&ctx->settings, 0, sizeof(ctx->settings));

    esp_err_t err = bme280_probe(ctx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Device probe failed: %s", esp_err_to_name(err));
        goto fail;
    }

    err = bme280_reset_device(ctx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to reset sensor: %s", esp_err_to_name(err));
        goto fail;
    }

    vTaskDelay(pdMS_TO_TICKS(10));

    err = bme280_read_calibration(ctx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read calibration: %s", esp_err_to_name(err));
        goto fail;
    }

    bme280_settings_t defaults;
    bme280_get_default_settings(&defaults);
    err = bme280_configure(ctx, &defaults);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to apply default configuration: %s", esp_err_to_name(err));
        goto fail;
    }

    if (!ctx->cfg.keep_channel_enabled) {
        (void)bme280_disconnect_internal(ctx, false);
    }

    *handle = ctx;
    ESP_LOGI(TAG, "%s initialised at address 0x%02X",
             ctx->has_humidity ? "BME280" : "BMP280",
             ctx->cfg.i2c_address);
    return ESP_OK;

fail:
    (void)bme280_disconnect_internal(ctx, true);
    free(ctx);
    return err;
}

esp_err_t bme280_deinit(bme280_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    (void)bme280_disconnect_internal(handle, true);
    free(handle);
    return ESP_OK;
}

esp_err_t bme280_configure(bme280_handle_t handle, const bme280_settings_t *settings)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(settings != NULL, ESP_ERR_INVALID_ARG, TAG, "settings pointer is NULL");

    bme280_mode_t previous_mode = handle->mode;

    if (handle->has_humidity) {
        esp_err_t err = bme280_write_u8(handle, BME280_REG_CTRL_HUM, (uint8_t)settings->humidity_oversampling & 0x07u);
        if (err != ESP_OK) {
            return err;
        }
    }

    uint8_t ctrl_meas = ((uint8_t)settings->temperature_oversampling << 5) |
                        ((uint8_t)settings->pressure_oversampling << 2) |
                        (uint8_t)BME280_MODE_SLEEP;
    esp_err_t err = bme280_write_u8(handle, BME280_REG_CTRL_MEAS, ctrl_meas);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t config = ((uint8_t)settings->standby_time << 5) |
                     ((uint8_t)settings->filter_coefficient << 2);
    err = bme280_write_u8(handle, BME280_REG_CONFIG, config);
    if (err != ESP_OK) {
        return err;
    }

    handle->settings = *settings;
    handle->mode = BME280_MODE_SLEEP;

    if (previous_mode != BME280_MODE_SLEEP) {
        err = bme280_set_mode(handle, previous_mode);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Failed to restore mode %d: %s", (int)previous_mode, esp_err_to_name(err));
        }
    }

    return ESP_OK;
}

esp_err_t bme280_set_mode(bme280_handle_t handle, bme280_mode_t mode)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    uint8_t ctrl_meas = 0;
    esp_err_t err = bme280_read_u8(handle, BME280_REG_CTRL_MEAS, &ctrl_meas);
    if (err != ESP_OK) {
        return err;
    }

    ctrl_meas = (uint8_t)((ctrl_meas & ~(uint8_t)0x03) | ((uint8_t)mode & 0x03));
    err = bme280_write_u8(handle, BME280_REG_CTRL_MEAS, ctrl_meas);
    if (err == ESP_OK) {
        handle->mode = mode;
    }

    return err;
}

esp_err_t bme280_get_mode(bme280_handle_t handle, bme280_mode_t *mode)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(mode != NULL, ESP_ERR_INVALID_ARG, TAG, "mode pointer is NULL");

    uint8_t ctrl_meas = 0;
    esp_err_t err = bme280_read_u8(handle, BME280_REG_CTRL_MEAS, &ctrl_meas);
    if (err != ESP_OK) {
        return err;
    }

    ctrl_meas &= 0x03;
    if (ctrl_meas == (uint8_t)(BME280_MODE_FORCED + 1)) {
        *mode = BME280_MODE_FORCED;
    } else {
        *mode = (bme280_mode_t)ctrl_meas;
    }

    return ESP_OK;
}

esp_err_t bme280_is_sampling(bme280_handle_t handle, bool *is_sampling)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(is_sampling != NULL, ESP_ERR_INVALID_ARG, TAG, "is_sampling pointer is NULL");

    uint8_t status = 0;
    esp_err_t err = bme280_read_u8(handle, BME280_REG_STATUS, &status);
    if (err == ESP_OK) {
        *is_sampling = (status & (1u << 3)) != 0u;
    }

    return err;
}

esp_err_t bme280_read_raw(bme280_handle_t handle,
                          int32_t *temperature,
                          uint32_t *pressure,
                          uint32_t *humidity)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    uint8_t buffer[8] = {0};
    size_t length = handle->has_humidity ? 8u : 6u;

    esp_err_t err = bme280_read_bytes(handle, BME280_REG_PRESS_MSB, buffer, length);
    if (err != ESP_OK) {
        return err;
    }

    int32_t adc_P = (int32_t)((buffer[0] << 12) | (buffer[1] << 4) | (buffer[2] >> 4));
    int32_t adc_T = (int32_t)((buffer[3] << 12) | (buffer[4] << 4) | (buffer[5] >> 4));
    int32_t adc_H = 0;
    if (handle->has_humidity) {
        adc_H = (int32_t)((buffer[6] << 8) | buffer[7]);
    }

    int32_t temp_comp = bme280_compensate_temperature(handle, adc_T);
    if (temperature != NULL) {
        *temperature = temp_comp;
    }

    if (pressure != NULL) {
        *pressure = bme280_compensate_pressure(handle, adc_P);
    }

    if (humidity != NULL) {
        if (handle->has_humidity) {
            *humidity = bme280_compensate_humidity(handle, adc_H);
        } else {
            *humidity = UINT32_MAX;
        }
    }

    return ESP_OK;
}

esp_err_t bme280_read_float(bme280_handle_t handle,
                            float *temperature,
                            float *pressure,
                            float *humidity)
{
    int32_t temperature_raw = 0;
    uint32_t pressure_raw = 0;
    uint32_t humidity_raw = UINT32_MAX;

    esp_err_t err = bme280_read_raw(handle,
                                    (temperature != NULL) ? &temperature_raw : NULL,
                                    (pressure != NULL) ? &pressure_raw : NULL,
                                    (humidity != NULL) ? &humidity_raw : NULL);
    if (err != ESP_OK) {
        return err;
    }

    if (temperature != NULL) {
        *temperature = (float)temperature_raw * 0.01f;
    }
    if (pressure != NULL) {
        *pressure = (float)pressure_raw * (1.0f / 256.0f);
    }
    if (humidity != NULL) {
        *humidity = (humidity_raw == UINT32_MAX) ? -1.0f : (float)humidity_raw * (1.0f / 1024.0f);
    }

    return ESP_OK;
}

static esp_err_t bme280_connect_internal(bme280_handle_t handle)
{
    if (handle->cfg.mux == NULL) {
        handle->channel_enabled = true;
        return ESP_OK;
    }

    if (handle->channel_enabled) {
        return ESP_OK;
    }

    esp_err_t err = tca9548a_enable_channel(handle->cfg.mux, handle->cfg.mux_channel);
    if (err == ESP_OK) {
        handle->channel_enabled = true;
        ESP_LOGD(TAG, "Mux channel %u enabled", (unsigned)handle->cfg.mux_channel);
    }

    return err;
}

static esp_err_t bme280_disconnect_internal(bme280_handle_t handle, bool force)
{
    if (handle->cfg.mux == NULL) {
        handle->channel_enabled = false;
        return ESP_OK;
    }

    if (!handle->channel_enabled) {
        return ESP_OK;
    }

    if (!force && handle->cfg.keep_channel_enabled) {
        return ESP_OK;
    }

    esp_err_t err = tca9548a_disable_channel(handle->cfg.mux, handle->cfg.mux_channel);
    if (err == ESP_OK) {
        handle->channel_enabled = false;
        ESP_LOGD(TAG, "Mux channel %u disabled", (unsigned)handle->cfg.mux_channel);
    }

    return err;
}

static esp_err_t bme280_acquire_channel(bme280_handle_t handle, bool *should_release)
{
    bool release = false;
    bool was_enabled = handle->channel_enabled;

    esp_err_t err = bme280_connect_internal(handle);
    if (err != ESP_OK) {
        return err;
    }

    if (!handle->cfg.keep_channel_enabled && !was_enabled) {
        release = true;
    }

    if (should_release != NULL) {
        *should_release = release;
    }

    return ESP_OK;
}

static void bme280_release_channel(bme280_handle_t handle, bool should_release)
{
    if (!should_release) {
        return;
    }

    esp_err_t err = bme280_disconnect_internal(handle, false);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to release mux channel %u: %s",
                 (unsigned)handle->cfg.mux_channel,
                 esp_err_to_name(err));
    }
}

static esp_err_t bme280_read_bytes(bme280_handle_t handle, uint8_t reg, uint8_t *data, size_t length)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(data != NULL || length == 0, ESP_ERR_INVALID_ARG, TAG, "data pointer is NULL");

    if (length == 0) {
        return ESP_OK;
    }

    bool should_release = false;
    bool bus_acquired = false;
    i2c_cmd_handle_t cmd = NULL;

    esp_err_t err = bme280_acquire_channel(handle, &should_release);
    if (err != ESP_OK) {
        return err;
    }

    err = i2c_handler_acquire_bus(0);
    if (err != ESP_OK) {
        bme280_release_channel(handle, should_release);
        return err;
    }
    bus_acquired = true;

    cmd = i2c_cmd_link_create();
    if (cmd == NULL) {
        err = ESP_ERR_NO_MEM;
        goto cleanup;
    }

    err = i2c_master_start(cmd);
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, (handle->cfg.i2c_address << 1) | I2C_MASTER_WRITE, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, reg, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_start(cmd);
    }
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, (handle->cfg.i2c_address << 1) | I2C_MASTER_READ, true);
    }
    if (err == ESP_OK) {
        if (length > 1) {
            err = i2c_master_read(cmd, data, length - 1, I2C_MASTER_ACK);
            if (err == ESP_OK) {
                err = i2c_master_read_byte(cmd, &data[length - 1], I2C_MASTER_NACK);
            }
        } else {
            err = i2c_master_read_byte(cmd, data, I2C_MASTER_NACK);
        }
    }
    if (err == ESP_OK) {
        err = i2c_master_stop(cmd);
    }
    if (err == ESP_OK) {
        err = i2c_handler_cmd_begin(cmd, 0);
    }

cleanup:
    if (cmd != NULL) {
        i2c_cmd_link_delete(cmd);
    }
    if (bus_acquired) {
        i2c_handler_release_bus();
    }
    bme280_release_channel(handle, should_release);
    return err;
}

static esp_err_t bme280_write_bytes(bme280_handle_t handle, uint8_t reg, const uint8_t *data, size_t length)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(data != NULL || length == 0, ESP_ERR_INVALID_ARG, TAG, "data pointer is NULL");

    if (length == 0) {
        return ESP_OK;
    }

    bool should_release = false;
    bool bus_acquired = false;
    i2c_cmd_handle_t cmd = NULL;

    esp_err_t err = bme280_acquire_channel(handle, &should_release);
    if (err != ESP_OK) {
        return err;
    }

    err = i2c_handler_acquire_bus(0);
    if (err != ESP_OK) {
        bme280_release_channel(handle, should_release);
        return err;
    }
    bus_acquired = true;

    cmd = i2c_cmd_link_create();
    if (cmd == NULL) {
        err = ESP_ERR_NO_MEM;
        goto cleanup;
    }

    err = i2c_master_start(cmd);
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, (handle->cfg.i2c_address << 1) | I2C_MASTER_WRITE, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, reg, true);
    }
    if (err == ESP_OK && length > 0) {
        err = i2c_master_write(cmd, data, length, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_stop(cmd);
    }
    if (err == ESP_OK) {
        err = i2c_handler_cmd_begin(cmd, 0);
    }

cleanup:
    if (cmd != NULL) {
        i2c_cmd_link_delete(cmd);
    }
    if (bus_acquired) {
        i2c_handler_release_bus();
    }
    bme280_release_channel(handle, should_release);
    return err;
}

static esp_err_t bme280_read_u8(bme280_handle_t handle, uint8_t reg, uint8_t *value)
{
    return bme280_read_bytes(handle, reg, value, 1);
}

static esp_err_t bme280_write_u8(bme280_handle_t handle, uint8_t reg, uint8_t value)
{
    return bme280_write_bytes(handle, reg, &value, 1);
}

static esp_err_t bme280_probe(bme280_handle_t handle)
{
    uint8_t chip_id = 0;
    esp_err_t err = bme280_read_u8(handle, BME280_REG_CHIP_ID, &chip_id);
    if (err != ESP_OK) {
        return err;
    }

    switch (chip_id) {
    case BME280_CHIP_ID:
        handle->has_humidity = true;
        break;
    case BMP280_CHIP_ID_0:
    case BMP280_CHIP_ID_1:
    case BMP280_CHIP_ID_2:
        handle->has_humidity = false;
        break;
    default:
        ESP_LOGE(TAG, "Unexpected chip ID 0x%02X", chip_id);
        return ESP_ERR_NOT_FOUND;
    }

    handle->chip_id = chip_id;
    ESP_LOGI(TAG, "%s detected (chip id 0x%02X)",
             handle->has_humidity ? "BME280" : "BMP280",
             chip_id);

    return ESP_OK;
}

static esp_err_t bme280_reset_device(bme280_handle_t handle)
{
    return bme280_write_u8(handle, BME280_REG_RESET, BME280_RESET_CMD);
}

static esp_err_t bme280_read_calibration(bme280_handle_t handle)
{
    uint8_t buffer[26] = {0};
    esp_err_t err = bme280_read_bytes(handle, BME280_REG_CALIB_START, buffer, sizeof(buffer));
    if (err != ESP_OK) {
        return err;
    }

    bme280_calibration_data_t *cal = &handle->calib;

    cal->dig_T1 = (uint16_t)(buffer[0] | (buffer[1] << 8));
    cal->dig_T2 = (int16_t)(buffer[2] | (buffer[3] << 8));
    cal->dig_T3 = (int16_t)(buffer[4] | (buffer[5] << 8));
    cal->dig_P1 = (uint16_t)(buffer[6] | (buffer[7] << 8));
    cal->dig_P2 = (int16_t)(buffer[8] | (buffer[9] << 8));
    cal->dig_P3 = (int16_t)(buffer[10] | (buffer[11] << 8));
    cal->dig_P4 = (int16_t)(buffer[12] | (buffer[13] << 8));
    cal->dig_P5 = (int16_t)(buffer[14] | (buffer[15] << 8));
    cal->dig_P6 = (int16_t)(buffer[16] | (buffer[17] << 8));
    cal->dig_P7 = (int16_t)(buffer[18] | (buffer[19] << 8));
    cal->dig_P8 = (int16_t)(buffer[20] | (buffer[21] << 8));
    cal->dig_P9 = (int16_t)(buffer[22] | (buffer[23] << 8));

    if (handle->has_humidity) {
        cal->dig_H1 = buffer[25];
        uint8_t hum_buf[7] = {0};
        err = bme280_read_bytes(handle, BME280_REG_CALIB_HUM, hum_buf, sizeof(hum_buf));
        if (err != ESP_OK) {
            return err;
        }

        cal->dig_H2 = (int16_t)(hum_buf[0] | (hum_buf[1] << 8));
        cal->dig_H3 = hum_buf[2];
        cal->dig_H4 = (int16_t)((hum_buf[3] << 4) | (hum_buf[4] & 0x0F));
        cal->dig_H5 = (int16_t)((hum_buf[4] >> 4) | (hum_buf[5] << 4));
        cal->dig_H6 = (int8_t)hum_buf[6];

        ESP_LOG_BUFFER_HEX_LEVEL(TAG, buffer, sizeof(buffer), ESP_LOG_DEBUG);
        ESP_LOG_BUFFER_HEX_LEVEL(TAG, hum_buf, sizeof(hum_buf), ESP_LOG_DEBUG);
    } else {
        cal->dig_H1 = 0;
        cal->dig_H2 = 0;
        cal->dig_H3 = 0;
        cal->dig_H4 = 0;
        cal->dig_H5 = 0;
        cal->dig_H6 = 0;
        ESP_LOG_BUFFER_HEX_LEVEL(TAG, buffer, sizeof(buffer), ESP_LOG_DEBUG);
    }

    return ESP_OK;
}

static int32_t bme280_compensate_temperature(bme280_handle_t handle, int32_t adc_T)
{
    const bme280_calibration_data_t *cal = &handle->calib;

    int32_t var1 = ((((adc_T >> 3) - ((int32_t)cal->dig_T1 << 1))) * ((int32_t)cal->dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - (int32_t)cal->dig_T1) * ((adc_T >> 4) - (int32_t)cal->dig_T1)) >> 12) *
                     (int32_t)cal->dig_T3) >> 14;

    handle->t_fine = var1 + var2;
    return (handle->t_fine * 5 + 128) >> 8;
}

static uint32_t bme280_compensate_pressure(bme280_handle_t handle, int32_t adc_P)
{
    const bme280_calibration_data_t *cal = &handle->calib;

    int64_t var1 = (int64_t)handle->t_fine - 128000;
    int64_t var2 = var1 * var1 * (int64_t)cal->dig_P6;
    var2 = var2 + ((var1 * (int64_t)cal->dig_P5) << 17);
    var2 = var2 + (((int64_t)cal->dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)cal->dig_P3) >> 8) + ((var1 * (int64_t)cal->dig_P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1) * (int64_t)cal->dig_P1) >> 33;

    if (var1 == 0) {
        return 0;
    }

    int64_t p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = ((int64_t)cal->dig_P9 * (p >> 13) * (p >> 13)) >> 25;
    var2 = ((int64_t)cal->dig_P8 * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((int64_t)cal->dig_P7) << 4);

    return (uint32_t)p;
}

static uint32_t bme280_compensate_humidity(bme280_handle_t handle, int32_t adc_H)
{
    const bme280_calibration_data_t *cal = &handle->calib;

    int32_t v_x1_u32r = handle->t_fine - 76800;
    v_x1_u32r = (((((adc_H << 14) - (((int32_t)cal->dig_H4) << 20) - (((int32_t)cal->dig_H5) * v_x1_u32r)) +
                    16384) >> 15) *
                 (((((((v_x1_u32r * (int32_t)cal->dig_H6) >> 10) *
                      ((v_x1_u32r * ((int32_t)cal->dig_H3) >> 11) + 32768)) >> 10) + 2097152) *
                    (int32_t)cal->dig_H2 + 8192) >> 14));
    v_x1_u32r -= (((((v_x1_u32r >> 15) * (v_x1_u32r >> 15)) >> 7) * (int32_t)cal->dig_H1) >> 4);
    v_x1_u32r = v_x1_u32r < 0 ? 0 : v_x1_u32r;
    v_x1_u32r = v_x1_u32r > 419430400 ? 419430400 : v_x1_u32r;

    return (uint32_t)(v_x1_u32r >> 12);
}

static esp_err_t bme280_drive_power(mcp23017_handle_t expander, bool enable, bool *changed)
{
    const uint16_t mask = BME280_POWER_GPIO_MASK;
    const uint16_t value = enable ? 0 : mask; /* Active-low: 0 enables, 1 disables */

    return mcp23017_write_gpio_mask(expander, mask, value, changed);
}

esp_err_t bme280_power_on(app_device_handles_t *handles)
{
    ESP_RETURN_ON_FALSE(handles != NULL, ESP_ERR_INVALID_ARG, TAG, "handles pointer is NULL");
    ESP_RETURN_ON_FALSE(handles->mcp23017 != NULL, ESP_ERR_INVALID_STATE, TAG, "MCP23017 handle missing");

    bool changed = false;
    esp_err_t err = bme280_drive_power(handles->mcp23017, true, &changed);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "BME280 power %s", changed ? "enabled" : "already enabled");
    } else {
        ESP_LOGE(TAG, "Failed to enable BME280 power: %s", esp_err_to_name(err));
    }

    return err;
}

esp_err_t bme280_power_off(app_device_handles_t *handles)
{
    ESP_RETURN_ON_FALSE(handles != NULL, ESP_ERR_INVALID_ARG, TAG, "handles pointer is NULL");
    ESP_RETURN_ON_FALSE(handles->mcp23017 != NULL, ESP_ERR_INVALID_STATE, TAG, "MCP23017 handle missing");

    bool changed = false;
    esp_err_t err = bme280_drive_power(handles->mcp23017, false, &changed);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "BME280 power %s", changed ? "disabled" : "already disabled");
    } else {
        ESP_LOGE(TAG, "Failed to disable BME280 power: %s", esp_err_to_name(err));
    }

    return err;
}
