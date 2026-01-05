#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TCA9548A_DEFAULT_I2C_ADDRESS (0x70)

struct tca9548a_context;
typedef struct tca9548a_context *tca9548a_handle_t;

typedef enum {
    TCA9548A_CHANNEL_0 = 0,
    TCA9548A_CHANNEL_1 = 1,
    TCA9548A_CHANNEL_2 = 2,
    TCA9548A_CHANNEL_3 = 3,
    TCA9548A_CHANNEL_4 = 4,
    TCA9548A_CHANNEL_5 = 5,
    TCA9548A_CHANNEL_6 = 6,
    TCA9548A_CHANNEL_7 = 7,
} tca9548a_channel_t;

typedef struct {
    uint8_t i2c_address;
    uint8_t initial_channel_mask;
} tca9548a_config_t;

static inline uint8_t tca9548a_channel_to_mask(tca9548a_channel_t channel)
{
    return (uint8_t)(1u << (unsigned)channel);
}

void tca9548a_get_default_config(tca9548a_config_t *config);

esp_err_t tca9548a_init(const tca9548a_config_t *config, tca9548a_handle_t *handle);

esp_err_t tca9548a_deinit(tca9548a_handle_t handle);

esp_err_t tca9548a_set_channel_mask(tca9548a_handle_t handle, uint8_t mask);

esp_err_t tca9548a_enable_channel(tca9548a_handle_t handle, tca9548a_channel_t channel);

esp_err_t tca9548a_disable_channel(tca9548a_handle_t handle, tca9548a_channel_t channel);

esp_err_t tca9548a_enable_channels(tca9548a_handle_t handle, uint8_t mask);

esp_err_t tca9548a_disable_channels(tca9548a_handle_t handle, uint8_t mask);

esp_err_t tca9548a_get_channel_mask(tca9548a_handle_t handle, uint8_t *mask);

#ifdef __cplusplus
}
#endif
