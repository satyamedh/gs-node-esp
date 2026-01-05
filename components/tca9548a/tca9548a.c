#include "tca9548a.h"

#include <stdbool.h>
#include <stdlib.h>

#include "esp_check.h"
#include "esp_log.h"
#include "i2c_handler.h"

#define TCA9548A_CHANNEL_MASK_ALL 0xFFu

static const char *TAG = "tca9548a";

struct tca9548a_context {
    tca9548a_config_t cfg;
    uint8_t channel_mask;
};

static bool tca9548a_channel_valid(tca9548a_channel_t channel)
{
    return channel >= TCA9548A_CHANNEL_0 && channel <= TCA9548A_CHANNEL_7;
}

static esp_err_t tca9548a_write_control(tca9548a_handle_t handle, uint8_t mask)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = i2c_handler_acquire_bus(0);
    if (err != ESP_OK) {
        return err;
    }

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (cmd == NULL) {
        i2c_handler_release_bus();
        return ESP_ERR_NO_MEM;
    }

    err = i2c_master_start(cmd);
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, (handle->cfg.i2c_address << 1) | I2C_MASTER_WRITE, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, mask, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_stop(cmd);
    }

    if (err == ESP_OK) {
        err = i2c_handler_cmd_begin(cmd, 0);
    }

    i2c_cmd_link_delete(cmd);
    i2c_handler_release_bus();

    if (err == ESP_OK) {
        handle->channel_mask = mask;
            ESP_LOGD(TAG, "Control mask updated to 0x%02X", (unsigned)mask);
    }

    return err;
}

void tca9548a_get_default_config(tca9548a_config_t *config)
{
    if (config == NULL) {
        return;
    }

    config->i2c_address = TCA9548A_DEFAULT_I2C_ADDRESS;
    config->initial_channel_mask = 0;
}

esp_err_t tca9548a_init(const tca9548a_config_t *config, tca9548a_handle_t *handle)
{
    ESP_RETURN_ON_FALSE(config != NULL, ESP_ERR_INVALID_ARG, TAG, "config pointer is NULL");
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    tca9548a_handle_t ctx = calloc(1, sizeof(*ctx));
    if (ctx == NULL) {
        return ESP_ERR_NO_MEM;
    }

    ctx->cfg = *config;
    ctx->channel_mask = 0;

    esp_err_t err = tca9548a_write_control(ctx, config->initial_channel_mask);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to program initial channel mask: %s", esp_err_to_name(err));
        free(ctx);
        return err;
    }

    *handle = ctx;

    ESP_LOGI(TAG, "TCA9548A initialised at address 0x%02X with mask 0x%02X", (unsigned)ctx->cfg.i2c_address,
             (unsigned)ctx->channel_mask);

    return ESP_OK;
}

esp_err_t tca9548a_deinit(tca9548a_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    free(handle);
    return ESP_OK;
}

esp_err_t tca9548a_set_channel_mask(tca9548a_handle_t handle, uint8_t mask)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    mask &= TCA9548A_CHANNEL_MASK_ALL;
    if (mask == handle->channel_mask) {
        return ESP_OK;
    }

    esp_err_t err = tca9548a_write_control(handle, mask);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Channel mask set to 0x%02X", (unsigned)mask);
    }

    return err;
}

esp_err_t tca9548a_enable_channel(tca9548a_handle_t handle, tca9548a_channel_t channel)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(tca9548a_channel_valid(channel), ESP_ERR_INVALID_ARG, TAG, "channel out of range");

        const uint8_t mask = tca9548a_channel_to_mask(channel);
        return tca9548a_enable_channels(handle, mask);
}

esp_err_t tca9548a_enable_channels(tca9548a_handle_t handle, uint8_t mask)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    const uint8_t desired = handle->channel_mask | (mask & TCA9548A_CHANNEL_MASK_ALL);
    if (desired == handle->channel_mask) {
        return ESP_OK;
    }

    esp_err_t err = tca9548a_write_control(handle, desired);
    if (err == ESP_OK) {
        ESP_LOGD(TAG, "Channels enabled: mask 0x%02X (active 0x%02X)", (unsigned)mask,
                 (unsigned)handle->channel_mask);
    }

    return err;
}

esp_err_t tca9548a_disable_channel(tca9548a_handle_t handle, tca9548a_channel_t channel)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(tca9548a_channel_valid(channel), ESP_ERR_INVALID_ARG, TAG, "channel out of range");

        const uint8_t mask = tca9548a_channel_to_mask(channel);
        return tca9548a_disable_channels(handle, mask);
}

esp_err_t tca9548a_disable_channels(tca9548a_handle_t handle, uint8_t mask)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    const uint8_t desired = handle->channel_mask & (uint8_t)~mask;
    if (desired == handle->channel_mask) {
        return ESP_OK;
    }

    esp_err_t err = tca9548a_write_control(handle, desired);
    if (err == ESP_OK) {
        ESP_LOGD(TAG, "Channels disabled: mask 0x%02X (active 0x%02X)", (unsigned)mask,
                 (unsigned)handle->channel_mask);
    }

    return err;
}

esp_err_t tca9548a_get_channel_mask(tca9548a_handle_t handle, uint8_t *mask)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(mask != NULL, ESP_ERR_INVALID_ARG, TAG, "mask pointer is NULL");

    *mask = handle->channel_mask;
    return ESP_OK;
}
