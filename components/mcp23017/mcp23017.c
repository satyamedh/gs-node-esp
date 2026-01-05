#include "mcp23017.h"

#include <stdbool.h>
#include <stdlib.h>

#include "esp_check.h"
#include "esp_log.h"
#include "i2c_handler.h"

#define MCP23017_REG_IODIRA   0x00
#define MCP23017_REG_IODIRB   0x01
#define MCP23017_REG_GPINTENA 0x04
#define MCP23017_REG_GPINTENB 0x05
#define MCP23017_REG_DEFVALA  0x06
#define MCP23017_REG_DEFVALB  0x07
#define MCP23017_REG_INTCONA  0x08
#define MCP23017_REG_INTCONB  0x09
#define MCP23017_REG_IOCONA   0x0A
#define MCP23017_REG_IOCONB   0x0B
#define MCP23017_REG_GPPUA    0x0C
#define MCP23017_REG_GPPUB    0x0D
#define MCP23017_REG_INTFA    0x0E
#define MCP23017_REG_INTFB    0x0F
#define MCP23017_REG_INTCAPA  0x10
#define MCP23017_REG_INTCAPB  0x11
#define MCP23017_REG_GPIOA    0x12
#define MCP23017_REG_GPIOB    0x13
#define MCP23017_REG_OLATA    0x14
#define MCP23017_REG_OLATB    0x15

#define MCP23017_IOCON_MIRROR (1u << 6)
#define MCP23017_IOCON_ODR    (1u << 2)
#define MCP23017_IOCON_INTPOL (1u << 1)

static const char *TAG = "mcp23017";

struct mcp23017_context {
    mcp23017_config_t cfg;
};

static esp_err_t mcp23017_write_register(mcp23017_handle_t handle, uint8_t reg, uint8_t value)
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
        err = i2c_master_write_byte(cmd, reg, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, value, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_stop(cmd);
    }

    if (err == ESP_OK) {
        err = i2c_handler_cmd_begin(cmd, 0);
    }

    i2c_cmd_link_delete(cmd);
    i2c_handler_release_bus();

    return err;
}

static esp_err_t mcp23017_write_register_pair(mcp23017_handle_t handle,
                                              uint8_t reg_a,
                                              uint8_t reg_b,
                                              uint16_t value)
{
    esp_err_t err = mcp23017_write_register(handle, reg_a, (uint8_t)(value & 0xFFu));
    if (err != ESP_OK) {
        return err;
    }

    return mcp23017_write_register(handle, reg_b, (uint8_t)((value >> 8) & 0xFFu));
}

static esp_err_t mcp23017_read_register(mcp23017_handle_t handle, uint8_t reg, uint8_t *value)
{
    if (handle == NULL || value == NULL) {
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
        err = i2c_master_write_byte(cmd, reg, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_start(cmd);
    }
    if (err == ESP_OK) {
    err = i2c_master_write_byte(cmd, (handle->cfg.i2c_address << 1) | I2C_MASTER_READ, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_read_byte(cmd, value, I2C_MASTER_NACK);
    }
    if (err == ESP_OK) {
        err = i2c_master_stop(cmd);
    }

    if (err == ESP_OK) {
        err = i2c_handler_cmd_begin(cmd, 0);
    }

    i2c_cmd_link_delete(cmd);
    i2c_handler_release_bus();

    return err;
}

static esp_err_t mcp23017_read_register_pair(mcp23017_handle_t handle,
                                             uint8_t reg_a,
                                             uint8_t reg_b,
                                             uint16_t *value)
{
    ESP_RETURN_ON_FALSE(value != NULL, ESP_ERR_INVALID_ARG, TAG, "value pointer is NULL");

    uint8_t low = 0;
    uint8_t high = 0;

    esp_err_t err = mcp23017_read_register(handle, reg_a, &low);
    if (err != ESP_OK) {
        return err;
    }

    err = mcp23017_read_register(handle, reg_b, &high);
    if (err != ESP_OK) {
        return err;
    }

    *value = (uint16_t)low | ((uint16_t)high << 8);
    return ESP_OK;
}

static esp_err_t mcp23017_write_masked_pair(mcp23017_handle_t handle,
                                            uint8_t reg_a,
                                            uint8_t reg_b,
                                            uint16_t mask,
                                            uint16_t value)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t current = 0;
    esp_err_t err = mcp23017_read_register_pair(handle, reg_a, reg_b, &current);
    if (err != ESP_OK) {
        return err;
    }

    const uint16_t desired = (current & (uint16_t)~mask) | (value & mask);
    if (desired == current) {
        return ESP_OK;
    }

    return mcp23017_write_register_pair(handle, reg_a, reg_b, desired);
}

void mcp23017_get_default_config(mcp23017_config_t *config)
{
    if (config == NULL) {
        return;
    }

    config->i2c_address = 0x20;
    config->direction_mask = 0xFFFFu;
    config->pullup_mask = 0x0000u;
}

esp_err_t mcp23017_init(const mcp23017_config_t *config, mcp23017_handle_t *handle)
{
    ESP_RETURN_ON_FALSE(config != NULL, ESP_ERR_INVALID_ARG, TAG, "config is NULL");
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    mcp23017_handle_t ctx = calloc(1, sizeof(*ctx));
    if (ctx == NULL) {
        return ESP_ERR_NO_MEM;
    }

    ctx->cfg = *config;

    uint8_t direction_bytes[2];
    uint8_t pullup_bytes[2];

    direction_bytes[0] = (uint8_t)(config->direction_mask & 0xFFu);
    direction_bytes[1] = (uint8_t)((config->direction_mask >> 8) & 0xFFu);

    pullup_bytes[0] = (uint8_t)(config->pullup_mask & 0xFFu);
    pullup_bytes[1] = (uint8_t)((config->pullup_mask >> 8) & 0xFFu);

    esp_err_t err = mcp23017_write_register(ctx, MCP23017_REG_IOCONA, 0x00);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to reset IOCONA: %s", esp_err_to_name(err));
        free(ctx);
        return err;
    }

    err = mcp23017_write_register(ctx, MCP23017_REG_IOCONB, 0x00);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to reset IOCONB: %s", esp_err_to_name(err));
        free(ctx);
        return err;
    }

    err = mcp23017_write_register(ctx, MCP23017_REG_IODIRA, direction_bytes[0]);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to write IODIRA: %s", esp_err_to_name(err));
        free(ctx);
        return err;
    }

    err = mcp23017_write_register(ctx, MCP23017_REG_IODIRB, direction_bytes[1]);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to write IODIRB: %s", esp_err_to_name(err));
        free(ctx);
        return err;
    }

    err = mcp23017_write_register(ctx, MCP23017_REG_GPPUA, pullup_bytes[0]);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to write GPPUA: %s", esp_err_to_name(err));
        free(ctx);
        return err;
    }

    err = mcp23017_write_register(ctx, MCP23017_REG_GPPUB, pullup_bytes[1]);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to write GPPUB: %s", esp_err_to_name(err));
        free(ctx);
        return err;
    }

    *handle = ctx;

    ESP_LOGI(TAG, "MCP23017 initialised at address 0x%02X", ctx->cfg.i2c_address);

    return ESP_OK;
}

esp_err_t mcp23017_deinit(mcp23017_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");

    free(handle);
    return ESP_OK;
}

esp_err_t mcp23017_read_gpio(mcp23017_handle_t handle, uint16_t *value)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");
    ESP_RETURN_ON_FALSE(value != NULL, ESP_ERR_INVALID_ARG, TAG, "value is NULL");

    uint8_t gpio_a = 0;
    uint8_t gpio_b = 0;

    esp_err_t err = mcp23017_read_register(handle, MCP23017_REG_GPIOA, &gpio_a);
    if (err != ESP_OK) {
        return err;
    }

    err = mcp23017_read_register(handle, MCP23017_REG_GPIOB, &gpio_b);
    if (err != ESP_OK) {
        return err;
    }

    *value = (uint16_t)gpio_a | ((uint16_t)gpio_b << 8);
    return ESP_OK;
}

esp_err_t mcp23017_write_gpio(mcp23017_handle_t handle, uint16_t value)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");

    const uint16_t outputs_mask = (uint16_t)~handle->cfg.direction_mask;
    const uint16_t write_value = value & outputs_mask;

    uint8_t gpio_a = (uint8_t)(write_value & 0xFFu);
    uint8_t gpio_b = (uint8_t)((write_value >> 8) & 0xFFu);

    esp_err_t err = mcp23017_write_register(handle, MCP23017_REG_GPIOA, gpio_a);
    if (err != ESP_OK) {
        return err;
    }

    return mcp23017_write_register(handle, MCP23017_REG_GPIOB, gpio_b);
}

esp_err_t mcp23017_write_gpio_mask(mcp23017_handle_t handle, uint16_t mask,
                                   uint16_t value, bool *changed)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");

    const uint16_t outputs_mask = (uint16_t)~handle->cfg.direction_mask;
    const uint16_t effective_mask = mask & outputs_mask;
    if (effective_mask == 0) {
        if (changed != NULL) {
            *changed = false;
        }
        return ESP_OK;
    }

    uint16_t current = 0;
    esp_err_t err = mcp23017_read_register_pair(handle, MCP23017_REG_OLATA,
                                                MCP23017_REG_OLATB, &current);
    if (err != ESP_OK) {
        return err;
    }

    uint16_t desired = (current & (uint16_t)~effective_mask) | (value & effective_mask);
    if (changed != NULL) {
        *changed = (desired != current);
    }

    if (desired == current) {
        return ESP_OK;
    }

    return mcp23017_write_gpio(handle, desired);
}

esp_err_t mcp23017_configure_interrupts(mcp23017_handle_t handle,
                                        const mcp23017_interrupt_config_t *config)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");
    ESP_RETURN_ON_FALSE(config != NULL, ESP_ERR_INVALID_ARG, TAG, "config pointer is NULL");

    const uint16_t inputs_mask = handle->cfg.direction_mask;
    const uint16_t invalid = config->enabled_mask & (uint16_t)~inputs_mask;
    if (invalid != 0) {
        ESP_LOGW(TAG, "Ignoring interrupt enable bits for output pins: 0x%04X", invalid);
    }

    const uint16_t enable_mask = config->enabled_mask & inputs_mask;
    const uint16_t compare_mask = config->compare_mask & inputs_mask;
    const uint16_t defval_mask = config->default_value_mask & inputs_mask;

    esp_err_t err = mcp23017_write_register_pair(handle, MCP23017_REG_GPINTENA,
                                                 MCP23017_REG_GPINTENB, enable_mask);
    if (err != ESP_OK) {
        return err;
    }

    err = mcp23017_write_register_pair(handle, MCP23017_REG_DEFVALA,
                                       MCP23017_REG_DEFVALB, defval_mask);
    if (err != ESP_OK) {
        return err;
    }

    err = mcp23017_write_register_pair(handle, MCP23017_REG_INTCONA,
                                       MCP23017_REG_INTCONB, compare_mask);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t iocon = 0;
    if (config->mirror) {
        iocon |= MCP23017_IOCON_MIRROR;
    }
    if (config->open_drain) {
        iocon |= MCP23017_IOCON_ODR;
    }
    if (config->active_high) {
        iocon |= MCP23017_IOCON_INTPOL;
    }

    err = mcp23017_write_register(handle, MCP23017_REG_IOCONA, iocon);
    if (err != ESP_OK) {
        return err;
    }

    return mcp23017_write_register(handle, MCP23017_REG_IOCONB, iocon);
}

esp_err_t mcp23017_interrupt_init(mcp23017_handle_t handle,
                                  bool mirror_lines,
                                  bool open_drain,
                                  bool active_high)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");

    mcp23017_interrupt_config_t cfg = {
        .enabled_mask = 0,
        .compare_mask = 0,
        .default_value_mask = 0,
        .mirror = mirror_lines,
        .open_drain = open_drain,
        .active_high = active_high,
    };

    return mcp23017_configure_interrupts(handle, &cfg);
}

esp_err_t mcp23017_interrupt_enable(mcp23017_handle_t handle, uint16_t mask)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");

    const uint16_t inputs_mask = handle->cfg.direction_mask;
    const uint16_t invalid = mask & (uint16_t)~inputs_mask;
    if (invalid != 0) {
        ESP_LOGW(TAG, "Ignoring interrupt enable bits for output pins: 0x%04X", invalid);
    }

    uint16_t current = 0;
    esp_err_t err = mcp23017_read_register_pair(handle, MCP23017_REG_GPINTENA,
                                                MCP23017_REG_GPINTENB, &current);
    if (err != ESP_OK) {
        return err;
    }

    const uint16_t updated = current | (mask & inputs_mask);
    if (updated == current) {
        return ESP_OK;
    }

    return mcp23017_write_register_pair(handle, MCP23017_REG_GPINTENA,
                                        MCP23017_REG_GPINTENB, updated);
}

esp_err_t mcp23017_interrupt_disable(mcp23017_handle_t handle, uint16_t mask)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");

    uint16_t current = 0;
    esp_err_t err = mcp23017_read_register_pair(handle, MCP23017_REG_GPINTENA,
                                                MCP23017_REG_GPINTENB, &current);
    if (err != ESP_OK) {
        return err;
    }

    const uint16_t updated = current & (uint16_t)~mask;
    if (updated == current) {
        return ESP_OK;
    }

    return mcp23017_write_register_pair(handle, MCP23017_REG_GPINTENA,
                                        MCP23017_REG_GPINTENB, updated);
}

esp_err_t mcp23017_interrupt_disable_all(mcp23017_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");

    return mcp23017_write_register_pair(handle, MCP23017_REG_GPINTENA,
                                        MCP23017_REG_GPINTENB, 0);
}

esp_err_t mcp23017_interrupt_configure_pins(mcp23017_handle_t handle,
                                            uint16_t mask,
                                            mcp23017_interrupt_mode_t mode,
                                            uint16_t defval_mask)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");

    const uint16_t inputs_mask = handle->cfg.direction_mask;
    const uint16_t valid_mask = mask & inputs_mask;
    const uint16_t ignored = mask & (uint16_t)~inputs_mask;

    if (ignored != 0) {
        ESP_LOGW(TAG, "Ignoring interrupt config for output pins: 0x%04X", ignored);
    }

    ESP_RETURN_ON_FALSE(valid_mask != 0, ESP_ERR_INVALID_ARG, TAG, "no input pins selected");

    uint16_t compare_value = (mode == MCP23017_INTERRUPT_MODE_COMPARE) ? valid_mask : 0;
    esp_err_t err = mcp23017_write_masked_pair(handle, MCP23017_REG_INTCONA, MCP23017_REG_INTCONB,
                                               valid_mask, compare_value);
    if (err != ESP_OK) {
        return err;
    }

    if (mode == MCP23017_INTERRUPT_MODE_COMPARE) {
        err = mcp23017_write_masked_pair(handle, MCP23017_REG_DEFVALA, MCP23017_REG_DEFVALB,
                                         valid_mask, defval_mask);
        if (err != ESP_OK) {
            return err;
        }
    }

    uint16_t current = 0;
    err = mcp23017_read_register_pair(handle, MCP23017_REG_GPINTENA,
                                      MCP23017_REG_GPINTENB, &current);
    if (err != ESP_OK) {
        return err;
    }

    const uint16_t desired = current | valid_mask;
    if (desired != current) {
        err = mcp23017_write_register_pair(handle, MCP23017_REG_GPINTENA,
                                           MCP23017_REG_GPINTENB, desired);
        if (err != ESP_OK) {
            return err;
        }
    }

    return ESP_OK;
}

esp_err_t mcp23017_read_interrupt_flags(mcp23017_handle_t handle, uint16_t *flags)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");

    return mcp23017_read_register_pair(handle, MCP23017_REG_INTFA,
                                       MCP23017_REG_INTFB, flags);
}

esp_err_t mcp23017_read_interrupt_capture(mcp23017_handle_t handle, uint16_t *captured_value)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");

    return mcp23017_read_register_pair(handle, MCP23017_REG_INTCAPA,
                                       MCP23017_REG_INTCAPB, captured_value);
}

esp_err_t mcp23017_interrupt_get_status(mcp23017_handle_t handle,
                                        mcp23017_interrupt_status_t *status)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle is NULL");
    ESP_RETURN_ON_FALSE(status != NULL, ESP_ERR_INVALID_ARG, TAG, "status pointer is NULL");

    uint16_t flags = 0;
    esp_err_t err = mcp23017_read_register_pair(handle, MCP23017_REG_INTFA,
                                                MCP23017_REG_INTFB, &flags);
    if (err != ESP_OK) {
        return err;
    }

    uint16_t captured = 0;
    err = mcp23017_read_register_pair(handle, MCP23017_REG_INTCAPA,
                                      MCP23017_REG_INTCAPB, &captured);
    if (err != ESP_OK) {
        return err;
    }

    status->flags = flags;
    status->captured = captured;
    return ESP_OK;
}
