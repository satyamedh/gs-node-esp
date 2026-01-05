#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "tca9548a.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VEML7700_I2C_ADDRESS (0x10)

struct veml7700_context;
typedef struct veml7700_context *veml7700_handle_t;

typedef struct {
    uint8_t i2c_address;
    tca9548a_handle_t mux;
    tca9548a_channel_t mux_channel;
    bool keep_channel_enabled;
    uint16_t als_conf;
    uint16_t power_saving;
} veml7700_config_t;

void veml7700_get_default_config(veml7700_config_t *config);

esp_err_t veml7700_init(const veml7700_config_t *config, veml7700_handle_t *handle);

esp_err_t veml7700_deinit(veml7700_handle_t handle);

esp_err_t veml7700_connect(veml7700_handle_t handle);

esp_err_t veml7700_disconnect(veml7700_handle_t handle);

esp_err_t veml7700_power_on(veml7700_handle_t handle);

esp_err_t veml7700_power_off(veml7700_handle_t handle);

esp_err_t veml7700_set_als_conf(veml7700_handle_t handle, uint16_t value);

esp_err_t veml7700_get_als_conf(veml7700_handle_t handle, uint16_t *value);

esp_err_t veml7700_set_power_saving(veml7700_handle_t handle, uint16_t value);

esp_err_t veml7700_get_power_saving(veml7700_handle_t handle, uint16_t *value);

esp_err_t veml7700_set_thresholds(veml7700_handle_t handle, uint16_t low, uint16_t high);

esp_err_t veml7700_read_als_raw(veml7700_handle_t handle, uint16_t *value);

esp_err_t veml7700_read_white_raw(veml7700_handle_t handle, uint16_t *value);

esp_err_t veml7700_read_interrupt_status(veml7700_handle_t handle, uint16_t *status);

esp_err_t veml7700_clear_interrupt_status(veml7700_handle_t handle);

#ifdef __cplusplus
}
#endif
