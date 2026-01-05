#include "veml7700.h"

#include <stdlib.h>

#include "esp_check.h"
#include "esp_log.h"
#include "i2c_handler.h"

#define VEML7700_REG_ALS_CONF   0x00
#define VEML7700_REG_ALS_WH     0x01
#define VEML7700_REG_ALS_WL     0x02
#define VEML7700_REG_PSM        0x03
#define VEML7700_REG_ALS_DATA   0x04
#define VEML7700_REG_WHITE_DATA 0x05
#define VEML7700_REG_INT_STATUS 0x06

#define VEML7700_ALS_CONF_SD_BIT (1u << 0)

static const char *TAG = "veml7700";

struct veml7700_context {
    veml7700_config_t cfg;
    bool channel_enabled;
    uint16_t als_conf_cache;
    uint16_t power_saving_cache;
};

static esp_err_t veml7700_connect_internal(veml7700_handle_t handle)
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

static esp_err_t veml7700_disconnect_internal(veml7700_handle_t handle)
{
    if (handle->cfg.mux == NULL) {
        handle->channel_enabled = false;
        return ESP_OK;
    }

    if (!handle->channel_enabled) {
        return ESP_OK;
    }

    esp_err_t err = tca9548a_disable_channel(handle->cfg.mux, handle->cfg.mux_channel);
    if (err == ESP_OK) {
        handle->channel_enabled = false;
        ESP_LOGD(TAG, "Mux channel %u disabled", (unsigned)handle->cfg.mux_channel);
    }

    return err;
}

static esp_err_t veml7700_acquire_channel(veml7700_handle_t handle, bool *should_release)
{
    bool release = false;
    bool was_enabled = handle->channel_enabled;

    esp_err_t err = veml7700_connect_internal(handle);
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

static void veml7700_release_channel(veml7700_handle_t handle, bool should_release)
{
    if (!should_release) {
        return;
    }

    esp_err_t err = veml7700_disconnect_internal(handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to release mux channel %u: %s", (unsigned)handle->cfg.mux_channel,
                 esp_err_to_name(err));
    }
}

static esp_err_t veml7700_write_register(veml7700_handle_t handle, uint8_t reg, uint16_t value)
{
    bool release_channel = false;
    esp_err_t err = veml7700_acquire_channel(handle, &release_channel);
    if (err != ESP_OK) {
        return err;
    }

    err = i2c_handler_acquire_bus(0);
    if (err != ESP_OK) {
        veml7700_release_channel(handle, release_channel);
        return err;
    }

    const uint8_t payload[2] = {
        (uint8_t)(value & 0xFFu),
        (uint8_t)((value >> 8) & 0xFFu),
    };

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (cmd == NULL) {
        i2c_handler_release_bus();
        veml7700_release_channel(handle, release_channel);
        return ESP_ERR_NO_MEM;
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

    i2c_cmd_link_delete(cmd);
    i2c_handler_release_bus();

    veml7700_release_channel(handle, release_channel);
    return err;
}

static esp_err_t veml7700_read_register(veml7700_handle_t handle, uint8_t reg, uint16_t *value)
{
    ESP_RETURN_ON_FALSE(value != NULL, ESP_ERR_INVALID_ARG, TAG, "value pointer is NULL");

    bool release_channel = false;
    esp_err_t err = veml7700_acquire_channel(handle, &release_channel);
    if (err != ESP_OK) {
        return err;
    }

    err = i2c_handler_acquire_bus(0);
    if (err != ESP_OK) {
        veml7700_release_channel(handle, release_channel);
        return err;
    }

    uint8_t buffer[2] = {0};

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (cmd == NULL) {
        i2c_handler_release_bus();
        veml7700_release_channel(handle, release_channel);
        return ESP_ERR_NO_MEM;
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

    i2c_cmd_link_delete(cmd);
    i2c_handler_release_bus();

    veml7700_release_channel(handle, release_channel);

    if (err == ESP_OK) {
        *value = (uint16_t)buffer[0] | ((uint16_t)buffer[1] << 8);
    }

    return err;
}

void veml7700_get_default_config(veml7700_config_t *config)
{
    if (config == NULL) {
        return;
    }

    config->i2c_address = VEML7700_I2C_ADDRESS;
    config->mux = NULL;
    config->mux_channel = TCA9548A_CHANNEL_0;
    config->keep_channel_enabled = false;
    config->als_conf = 0x0000u;
    config->power_saving = 0x0000u;
}

esp_err_t veml7700_init(const veml7700_config_t *config, veml7700_handle_t *handle)
{
    ESP_RETURN_ON_FALSE(config != NULL, ESP_ERR_INVALID_ARG, TAG, "config pointer is NULL");
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    if (i2c_handler_get_port() == I2C_NUM_MAX) {
        ESP_LOGE(TAG, "I2C handler not initialised");
        return ESP_ERR_INVALID_STATE;
    }

    veml7700_handle_t ctx = calloc(1, sizeof(*ctx));
    if (ctx == NULL) {
        return ESP_ERR_NO_MEM;
    }

    ctx->cfg = *config;
    if (ctx->cfg.i2c_address == 0) {
        ctx->cfg.i2c_address = VEML7700_I2C_ADDRESS;
    }
    ctx->channel_enabled = false;

    esp_err_t err = veml7700_connect_internal(ctx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable mux channel %u: %s", (unsigned)ctx->cfg.mux_channel,
                 esp_err_to_name(err));
        free(ctx);
        return err;
    }

    ctx->als_conf_cache = ctx->cfg.als_conf;
    ctx->power_saving_cache = ctx->cfg.power_saving;

    err = veml7700_write_register(ctx, VEML7700_REG_ALS_CONF, ctx->cfg.als_conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to write ALS_CONF: %s", esp_err_to_name(err));
        veml7700_disconnect_internal(ctx);
        free(ctx);
        return err;
    }

    err = veml7700_write_register(ctx, VEML7700_REG_PSM, ctx->cfg.power_saving);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to write PSM: %s", esp_err_to_name(err));
        veml7700_disconnect_internal(ctx);
        free(ctx);
        return err;
    }

    err = veml7700_power_on(ctx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to power on VEML7700: %s", esp_err_to_name(err));
        veml7700_disconnect_internal(ctx);
        free(ctx);
        return err;
    }

    if (!ctx->cfg.keep_channel_enabled) {
        veml7700_disconnect_internal(ctx);
    }

    *handle = ctx;
    ESP_LOGI(TAG, "VEML7700 initialised at address 0x%02X", ctx->cfg.i2c_address);
    return ESP_OK;
}

esp_err_t veml7700_deinit(veml7700_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    veml7700_disconnect_internal(handle);

    free(handle);
    return ESP_OK;
}

esp_err_t veml7700_connect(veml7700_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    return veml7700_connect_internal(handle);
}

esp_err_t veml7700_disconnect(veml7700_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    return veml7700_disconnect_internal(handle);
}

esp_err_t veml7700_power_on(veml7700_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    uint16_t conf = 0;
    esp_err_t err = veml7700_read_register(handle, VEML7700_REG_ALS_CONF, &conf);
    if (err != ESP_OK) {
        return err;
    }

    handle->als_conf_cache = conf;
    if ((conf & VEML7700_ALS_CONF_SD_BIT) == 0u) {
        return ESP_OK;
    }

    conf &= (uint16_t)~VEML7700_ALS_CONF_SD_BIT;
    err = veml7700_write_register(handle, VEML7700_REG_ALS_CONF, conf);
    if (err == ESP_OK) {
        handle->als_conf_cache = conf;
        ESP_LOGI(TAG, "VEML7700 powered on");
    }

    return err;
}

esp_err_t veml7700_power_off(veml7700_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    uint16_t conf = 0;
    esp_err_t err = veml7700_read_register(handle, VEML7700_REG_ALS_CONF, &conf);
    if (err != ESP_OK) {
        return err;
    }

    handle->als_conf_cache = conf;
    if ((conf & VEML7700_ALS_CONF_SD_BIT) != 0u) {
        return ESP_OK;
    }

    conf |= VEML7700_ALS_CONF_SD_BIT;
    err = veml7700_write_register(handle, VEML7700_REG_ALS_CONF, conf);
    if (err == ESP_OK) {
        handle->als_conf_cache = conf;
        ESP_LOGI(TAG, "VEML7700 powered off");
    }

    return err;
}

esp_err_t veml7700_set_als_conf(veml7700_handle_t handle, uint16_t value)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    esp_err_t err = veml7700_write_register(handle, VEML7700_REG_ALS_CONF, value);
    if (err == ESP_OK) {
        handle->als_conf_cache = value;
    }
    return err;
}

esp_err_t veml7700_get_als_conf(veml7700_handle_t handle, uint16_t *value)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(value != NULL, ESP_ERR_INVALID_ARG, TAG, "value pointer is NULL");

    esp_err_t err = veml7700_read_register(handle, VEML7700_REG_ALS_CONF, value);
    if (err == ESP_OK) {
        handle->als_conf_cache = *value;
    }
    return err;
}

esp_err_t veml7700_set_power_saving(veml7700_handle_t handle, uint16_t value)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    esp_err_t err = veml7700_write_register(handle, VEML7700_REG_PSM, value);
    if (err == ESP_OK) {
        handle->power_saving_cache = value;
    }
    return err;
}

esp_err_t veml7700_get_power_saving(veml7700_handle_t handle, uint16_t *value)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(value != NULL, ESP_ERR_INVALID_ARG, TAG, "value pointer is NULL");

    esp_err_t err = veml7700_read_register(handle, VEML7700_REG_PSM, value);
    if (err == ESP_OK) {
        handle->power_saving_cache = *value;
    }
    return err;
}

esp_err_t veml7700_set_thresholds(veml7700_handle_t handle, uint16_t low, uint16_t high)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    esp_err_t err = veml7700_write_register(handle, VEML7700_REG_ALS_WH, high);
    if (err != ESP_OK) {
        return err;
    }

    return veml7700_write_register(handle, VEML7700_REG_ALS_WL, low);
}

esp_err_t veml7700_read_als_raw(veml7700_handle_t handle, uint16_t *value)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(value != NULL, ESP_ERR_INVALID_ARG, TAG, "value pointer is NULL");

    return veml7700_read_register(handle, VEML7700_REG_ALS_DATA, value);
}

esp_err_t veml7700_read_white_raw(veml7700_handle_t handle, uint16_t *value)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(value != NULL, ESP_ERR_INVALID_ARG, TAG, "value pointer is NULL");

    return veml7700_read_register(handle, VEML7700_REG_WHITE_DATA, value);
}

esp_err_t veml7700_read_interrupt_status(veml7700_handle_t handle, uint16_t *status)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(status != NULL, ESP_ERR_INVALID_ARG, TAG, "status pointer is NULL");

    return veml7700_read_register(handle, VEML7700_REG_INT_STATUS, status);
}

esp_err_t veml7700_clear_interrupt_status(veml7700_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    return veml7700_write_register(handle, VEML7700_REG_INT_STATUS, 0x0000u);
}
