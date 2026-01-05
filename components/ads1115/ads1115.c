#include "ads1115.h"

#include <stdlib.h>

#include "app_devices.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "i2c_handler.h"

#define ADS1115_POINTER_CONVERSION 0x00u
#define ADS1115_POINTER_CONFIG     0x01u
#define ADS1115_POINTER_LO_THRESH  0x02u
#define ADS1115_POINTER_HI_THRESH  0x03u

#define ADS1115_OS_BIT             0x8000u

struct ads1115_context {
    ads1115_config_t cfg;
    ads1115_settings_t settings;
    uint16_t config_shadow;
    bool channel_enabled;
};

static const char *TAG = "ads1115";

static esp_err_t ads1115_connect_internal(ads1115_handle_t handle);
static esp_err_t ads1115_disconnect_internal(ads1115_handle_t handle, bool force);
static esp_err_t ads1115_acquire_channel(ads1115_handle_t handle, bool *should_release);
static void ads1115_release_channel(ads1115_handle_t handle, bool should_release);
static esp_err_t ads1115_write_register(ads1115_handle_t handle, uint8_t reg, uint16_t value);
static esp_err_t ads1115_read_register(ads1115_handle_t handle, uint8_t reg, uint16_t *value);
static uint16_t ads1115_build_config_register(const ads1115_settings_t *settings);

void ads1115_get_default_config(ads1115_config_t *config)
{
    if (config == NULL) {
        return;
    }

    config->i2c_address = ADS1115_I2C_ADDRESS;
    config->mux = NULL;
    config->mux_channel = TCA9548A_CHANNEL_0;
    config->keep_channel_enabled = false;
}

void ads1115_get_default_settings(ads1115_settings_t *settings)
{
    if (settings == NULL) {
        return;
    }

    settings->mux = ADS1115_MUX_SINGLE_AIN0;
    settings->pga = ADS1115_PGA_FSR_2_048V;
    settings->mode = ADS1115_MODE_SINGLE_SHOT;
    settings->data_rate = ADS1115_DATA_RATE_1600SPS;
    settings->comparator_mode = ADS1115_COMPARATOR_MODE_TRADITIONAL;
    settings->comparator_polarity = ADS1115_COMPARATOR_POLARITY_ACTIVE_LOW;
    settings->comparator_latch = ADS1115_COMPARATOR_LATCH_NONLATCHING;
    settings->comparator_queue = ADS1115_COMPARATOR_QUEUE_DISABLED;
}

esp_err_t ads1115_init(const ads1115_config_t *config, ads1115_handle_t *handle)
{
    ESP_RETURN_ON_FALSE(config != NULL, ESP_ERR_INVALID_ARG, TAG, "config pointer is NULL");
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    if (i2c_handler_get_port() == I2C_NUM_MAX) {
        ESP_LOGE(TAG, "I2C handler not initialised");
        return ESP_ERR_INVALID_STATE;
    }

    ads1115_handle_t ctx = calloc(1, sizeof(*ctx));
    if (ctx == NULL) {
        return ESP_ERR_NO_MEM;
    }

    ctx->cfg = *config;
    if (ctx->cfg.i2c_address == 0) {
        ctx->cfg.i2c_address = ADS1115_I2C_ADDRESS;
    }
    ctx->channel_enabled = false;

    ads1115_settings_t defaults;
    ads1115_get_default_settings(&defaults);

    esp_err_t err = ads1115_configure(ctx, &defaults);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to apply ADS1115 defaults: %s", esp_err_to_name(err));
        goto fail;
    }

    if (ctx->settings.mode == ADS1115_MODE_SINGLE_SHOT) {
        /* Leave the device idle; a conversion will be triggered on demand. */
    }

    if (!ctx->cfg.keep_channel_enabled) {
        (void)ads1115_disconnect_internal(ctx, false);
    }

    *handle = ctx;
    ESP_LOGI(TAG, "ADS1115 initialised at address 0x%02X", ctx->cfg.i2c_address);
    return ESP_OK;

fail:
    (void)ads1115_disconnect_internal(ctx, true);
    free(ctx);
    return err;
}

esp_err_t ads1115_deinit(ads1115_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    (void)ads1115_disconnect_internal(handle, true);
    free(handle);
    return ESP_OK;
}

esp_err_t ads1115_configure(ads1115_handle_t handle, const ads1115_settings_t *settings)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(settings != NULL, ESP_ERR_INVALID_ARG, TAG, "settings pointer is NULL");

    uint16_t config_value = ads1115_build_config_register(settings);
    esp_err_t err = ads1115_write_register(handle, ADS1115_POINTER_CONFIG, config_value);
    if (err != ESP_OK) {
        return err;
    }

    handle->settings = *settings;
    handle->config_shadow = config_value & (uint16_t)~ADS1115_OS_BIT;
    return ESP_OK;
}

esp_err_t ads1115_start_single_shot(ads1115_handle_t handle, ads1115_mux_t mux)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    uint16_t config_value = (handle->config_shadow & (uint16_t)~ADS1115_MUX_MASK) |
                            ((uint16_t)mux & ADS1115_MUX_MASK);

    if (handle->settings.mode == ADS1115_MODE_SINGLE_SHOT) {
        config_value |= ADS1115_OS_BIT;
    }

    esp_err_t err = ads1115_write_register(handle, ADS1115_POINTER_CONFIG, config_value);
    if (err == ESP_OK) {
        handle->settings.mux = mux;
        handle->config_shadow = config_value & (uint16_t)~ADS1115_OS_BIT;
    }

    return err;
}

esp_err_t ads1115_get_conversion_state(ads1115_handle_t handle, bool *ready)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(ready != NULL, ESP_ERR_INVALID_ARG, TAG, "ready pointer is NULL");

    uint16_t config_value = 0;
    esp_err_t err = ads1115_read_register(handle, ADS1115_POINTER_CONFIG, &config_value);
    if (err == ESP_OK) {
        *ready = (config_value & ADS1115_OS_BIT) != 0u;
    }

    return err;
}

esp_err_t ads1115_read_conversion(ads1115_handle_t handle, int16_t *value)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(value != NULL, ESP_ERR_INVALID_ARG, TAG, "value pointer is NULL");

    uint16_t raw = 0;
    esp_err_t err = ads1115_read_register(handle, ADS1115_POINTER_CONVERSION, &raw);
    if (err == ESP_OK) {
        *value = (int16_t)raw;
    }

    return err;
}

esp_err_t ads1115_set_thresholds(ads1115_handle_t handle, uint16_t low, uint16_t high)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    esp_err_t err = ads1115_write_register(handle, ADS1115_POINTER_LO_THRESH, low);
    if (err != ESP_OK) {
        return err;
    }

    return ads1115_write_register(handle, ADS1115_POINTER_HI_THRESH, high);
}

esp_err_t ads1115_get_thresholds(ads1115_handle_t handle, uint16_t *low, uint16_t *high)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    if (low != NULL) {
        esp_err_t err = ads1115_read_register(handle, ADS1115_POINTER_LO_THRESH, low);
        if (err != ESP_OK) {
            return err;
        }
    }

    if (high != NULL) {
        esp_err_t err = ads1115_read_register(handle, ADS1115_POINTER_HI_THRESH, high);
        if (err != ESP_OK) {
            return err;
        }
    }

    return ESP_OK;
}

static esp_err_t ads1115_connect_internal(ads1115_handle_t handle)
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

static esp_err_t ads1115_disconnect_internal(ads1115_handle_t handle, bool force)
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

static esp_err_t ads1115_acquire_channel(ads1115_handle_t handle, bool *should_release)
{
    if (should_release != NULL) {
        *should_release = false;
    }

    esp_err_t err = ads1115_connect_internal(handle);
    if (err != ESP_OK) {
        return err;
    }

    if (should_release != NULL && !handle->cfg.keep_channel_enabled) {
        *should_release = true;
    }

    return ESP_OK;
}

static void ads1115_release_channel(ads1115_handle_t handle, bool should_release)
{
    if (handle == NULL || !should_release) {
        return;
    }

    (void)ads1115_disconnect_internal(handle, false);
}

static esp_err_t ads1115_write_register(ads1115_handle_t handle, uint8_t reg, uint16_t value)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    bool should_release = false;
    bool bus_acquired = false;
    i2c_cmd_handle_t cmd = NULL;
    uint8_t payload[2] = {
        (uint8_t)(value >> 8),
        (uint8_t)(value & 0xFF)
    };

    esp_err_t err = ads1115_acquire_channel(handle, &should_release);
    if (err != ESP_OK) {
        return err;
    }

    err = i2c_handler_acquire_bus(0);
    if (err != ESP_OK) {
        ads1115_release_channel(handle, should_release);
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
        err = i2c_master_write(cmd, payload, sizeof(payload), true);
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
    ads1115_release_channel(handle, should_release);
    return err;
}

static esp_err_t ads1115_read_register(ads1115_handle_t handle, uint8_t reg, uint16_t *value)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(value != NULL, ESP_ERR_INVALID_ARG, TAG, "value pointer is NULL");

    bool should_release = false;
    bool bus_acquired = false;
    i2c_cmd_handle_t cmd = NULL;
    uint8_t buffer[2] = {0};

    esp_err_t err = ads1115_acquire_channel(handle, &should_release);
    if (err != ESP_OK) {
        return err;
    }

    err = i2c_handler_acquire_bus(0);
    if (err != ESP_OK) {
        ads1115_release_channel(handle, should_release);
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
        err = i2c_master_read(cmd, buffer, 1, I2C_MASTER_ACK);
    }
    if (err == ESP_OK) {
        err = i2c_master_read_byte(cmd, &buffer[1], I2C_MASTER_NACK);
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
    ads1115_release_channel(handle, should_release);

    if (err == ESP_OK) {
        *value = (uint16_t)((uint16_t)buffer[0] << 8) | (uint16_t)buffer[1];
    }

    return err;
}

static uint16_t ads1115_build_config_register(const ads1115_settings_t *settings)
{
    uint16_t value = 0;
    value |= (uint16_t)settings->mux & ADS1115_MUX_MASK;
    value |= (uint16_t)settings->pga & ADS1115_PGA_MASK;
    value |= (uint16_t)settings->mode & ADS1115_MODE_MASK;
    value |= (uint16_t)settings->data_rate & ADS1115_DATA_RATE_MASK;
    value |= (uint16_t)settings->comparator_mode & ADS1115_COMP_MODE_MASK;
    value |= (uint16_t)settings->comparator_polarity & ADS1115_COMP_POL_MASK;
    value |= (uint16_t)settings->comparator_latch & ADS1115_COMP_LAT_MASK;
    value |= (uint16_t)settings->comparator_queue & ADS1115_COMP_QUE_MASK;
    return value;
}

static esp_err_t ads1115_drive_power(mcp23017_handle_t expander, bool enable, bool *changed)
{
    const uint16_t mask = ADS1115_POWER_GPIO_MASK;
    const uint16_t value = enable ? 0 : mask;

    return mcp23017_write_gpio_mask(expander, mask, value, changed);
}

esp_err_t ads1115_power_on(app_device_handles_t *handles)
{
    ESP_RETURN_ON_FALSE(handles != NULL, ESP_ERR_INVALID_ARG, TAG, "handles pointer is NULL");
    ESP_RETURN_ON_FALSE(handles->mcp23017 != NULL, ESP_ERR_INVALID_STATE, TAG, "MCP23017 handle missing");

    bool changed = false;
    esp_err_t err = ads1115_drive_power(handles->mcp23017, true, &changed);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "ADS1115 power %s", changed ? "enabled" : "already enabled");
    } else {
        ESP_LOGE(TAG, "Failed to enable ADS1115 power: %s", esp_err_to_name(err));
    }

    return err;
}

esp_err_t ads1115_power_off(app_device_handles_t *handles)
{
    ESP_RETURN_ON_FALSE(handles != NULL, ESP_ERR_INVALID_ARG, TAG, "handles pointer is NULL");
    ESP_RETURN_ON_FALSE(handles->mcp23017 != NULL, ESP_ERR_INVALID_STATE, TAG, "MCP23017 handle missing");

    bool changed = false;
    esp_err_t err = ads1115_drive_power(handles->mcp23017, false, &changed);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "ADS1115 power %s", changed ? "disabled" : "already disabled");
    } else {
        ESP_LOGE(TAG, "Failed to disable ADS1115 power: %s", esp_err_to_name(err));
    }

    return err;
}
