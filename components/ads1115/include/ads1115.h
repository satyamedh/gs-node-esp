#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "mcp23017.h"
#include "tca9548a.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ADS1115_I2C_ADDRESS (0x48)
#define ADS1115_POWER_GPIO_MASK MCP23017_PIN_GPB(1)

#define ADS1115_MUX_MASK 0x7000u
#define ADS1115_PGA_MASK 0x0E00u
#define ADS1115_MODE_MASK 0x0100u
#define ADS1115_DATA_RATE_MASK 0x00E0u
#define ADS1115_COMP_MODE_MASK 0x0010u
#define ADS1115_COMP_POL_MASK 0x0008u
#define ADS1115_COMP_LAT_MASK 0x0004u
#define ADS1115_COMP_QUE_MASK 0x0003u

typedef enum {
    ADS1115_MUX_DIFF_AIN0_AIN1 = 0x0000,
    ADS1115_MUX_DIFF_AIN0_AIN3 = 0x1000,
    ADS1115_MUX_DIFF_AIN1_AIN3 = 0x2000,
    ADS1115_MUX_DIFF_AIN2_AIN3 = 0x3000,
    ADS1115_MUX_SINGLE_AIN0 = 0x4000,
    ADS1115_MUX_SINGLE_AIN1 = 0x5000,
    ADS1115_MUX_SINGLE_AIN2 = 0x6000,
    ADS1115_MUX_SINGLE_AIN3 = 0x7000,
} ads1115_mux_t;

typedef enum {
    ADS1115_PGA_FSR_6_144V = 0x0000,
    ADS1115_PGA_FSR_4_096V = 0x0200,
    ADS1115_PGA_FSR_2_048V = 0x0400,
    ADS1115_PGA_FSR_1_024V = 0x0600,
    ADS1115_PGA_FSR_0_512V = 0x0800,
    ADS1115_PGA_FSR_0_256V = 0x0A00,
} ads1115_pga_t;

typedef enum {
    ADS1115_MODE_CONTINUOUS = 0x0000,
    ADS1115_MODE_SINGLE_SHOT = 0x0100,
} ads1115_mode_t;

typedef enum {
    ADS1115_DATA_RATE_128SPS = 0x0000,
    ADS1115_DATA_RATE_250SPS = 0x0020,
    ADS1115_DATA_RATE_490SPS = 0x0040,
    ADS1115_DATA_RATE_920SPS = 0x0060,
    ADS1115_DATA_RATE_1600SPS = 0x0080,
    ADS1115_DATA_RATE_2400SPS = 0x00A0,
    ADS1115_DATA_RATE_3300SPS = 0x00C0,
} ads1115_data_rate_t;

typedef enum {
    ADS1115_COMPARATOR_MODE_TRADITIONAL = 0x0000,
    ADS1115_COMPARATOR_MODE_WINDOW = 0x0010,
} ads1115_comparator_mode_t;

typedef enum {
    ADS1115_COMPARATOR_POLARITY_ACTIVE_LOW = 0x0000,
    ADS1115_COMPARATOR_POLARITY_ACTIVE_HIGH = 0x0008,
} ads1115_comparator_polarity_t;

typedef enum {
    ADS1115_COMPARATOR_LATCH_NONLATCHING = 0x0000,
    ADS1115_COMPARATOR_LATCH_LATCHING = 0x0004,
} ads1115_comparator_latch_t;

typedef enum {
    ADS1115_COMPARATOR_QUEUE_ASSERT_ONE = 0x0000,
    ADS1115_COMPARATOR_QUEUE_ASSERT_TWO = 0x0001,
    ADS1115_COMPARATOR_QUEUE_ASSERT_FOUR = 0x0002,
    ADS1115_COMPARATOR_QUEUE_DISABLED = 0x0003,
} ads1115_comparator_queue_t;

#ifndef ADS1115_HANDLE_T_DEFINED
#define ADS1115_HANDLE_T_DEFINED
struct ads1115_context;
typedef struct ads1115_context *ads1115_handle_t;
#endif

typedef struct {
    uint8_t i2c_address;
    tca9548a_handle_t mux;
    tca9548a_channel_t mux_channel;
    bool keep_channel_enabled;
} ads1115_config_t;

typedef struct {
    ads1115_mux_t mux;
    ads1115_pga_t pga;
    ads1115_mode_t mode;
    ads1115_data_rate_t data_rate;
    ads1115_comparator_mode_t comparator_mode;
    ads1115_comparator_polarity_t comparator_polarity;
    ads1115_comparator_latch_t comparator_latch;
    ads1115_comparator_queue_t comparator_queue;
} ads1115_settings_t;

#ifndef APP_DEVICE_HANDLES_T_DEFINED
struct app_device_handles;
typedef struct app_device_handles app_device_handles_t;
#define APP_DEVICE_HANDLES_T_DEFINED
#endif

void ads1115_get_default_config(ads1115_config_t *config);
void ads1115_get_default_settings(ads1115_settings_t *settings);

esp_err_t ads1115_init(const ads1115_config_t *config, ads1115_handle_t *handle);
esp_err_t ads1115_deinit(ads1115_handle_t handle);

esp_err_t ads1115_configure(ads1115_handle_t handle, const ads1115_settings_t *settings);
esp_err_t ads1115_start_single_shot(ads1115_handle_t handle, ads1115_mux_t mux);
esp_err_t ads1115_get_conversion_state(ads1115_handle_t handle, bool *ready);
esp_err_t ads1115_read_conversion(ads1115_handle_t handle, int16_t *value);
esp_err_t ads1115_set_thresholds(ads1115_handle_t handle, uint16_t low, uint16_t high);
esp_err_t ads1115_get_thresholds(ads1115_handle_t handle, uint16_t *low, uint16_t *high);

esp_err_t ads1115_power_on(app_device_handles_t *handles);
esp_err_t ads1115_power_off(app_device_handles_t *handles);

#ifdef __cplusplus
}
#endif
