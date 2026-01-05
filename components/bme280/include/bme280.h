#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "mcp23017.h"
#include "tca9548a.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BME280_I2C_ADDRESS (0x76)
#define BME280_POWER_GPIO_MASK MCP23017_PIN_GPB(0)

#ifndef BME280_HANDLE_T_DEFINED
#define BME280_HANDLE_T_DEFINED
struct bme280_context;
typedef struct bme280_context *bme280_handle_t;
#endif

typedef enum {
	BME280_OVERSAMPLING_SKIP = 0,
	BME280_OVERSAMPLING_X1,
	BME280_OVERSAMPLING_X2,
	BME280_OVERSAMPLING_X4,
	BME280_OVERSAMPLING_X8,
	BME280_OVERSAMPLING_X16,
} bme280_oversampling_t;

typedef enum {
	BME280_FILTER_OFF = 0,
	BME280_FILTER_COEFF_2,
	BME280_FILTER_COEFF_4,
	BME280_FILTER_COEFF_8,
	BME280_FILTER_COEFF_16,
} bme280_filter_coefficient_t;

typedef enum {
	BME280_STANDBY_0_5_MS = 0,
	BME280_STANDBY_62_5_MS,
	BME280_STANDBY_125_MS,
	BME280_STANDBY_250_MS,
	BME280_STANDBY_500_MS,
	BME280_STANDBY_1000_MS,
	BME280_STANDBY_10_MS,
	BME280_STANDBY_20_MS,
} bme280_standby_time_t;

typedef enum {
	BME280_MODE_SLEEP = 0,
	BME280_MODE_FORCED = 1,
	BME280_MODE_NORMAL = 3,
} bme280_mode_t;

typedef struct {
	uint8_t i2c_address;
	tca9548a_handle_t mux;
	tca9548a_channel_t mux_channel;
	bool keep_channel_enabled;
} bme280_config_t;

typedef struct {
	bme280_oversampling_t temperature_oversampling;
	bme280_oversampling_t pressure_oversampling;
	bme280_oversampling_t humidity_oversampling;
	bme280_filter_coefficient_t filter_coefficient;
	bme280_standby_time_t standby_time;
} bme280_settings_t;

#ifndef APP_DEVICE_HANDLES_T_DEFINED
struct app_device_handles;
typedef struct app_device_handles app_device_handles_t;
#define APP_DEVICE_HANDLES_T_DEFINED
#endif

void bme280_get_default_config(bme280_config_t *config);
void bme280_get_default_settings(bme280_settings_t *settings);

esp_err_t bme280_init(const bme280_config_t *config, bme280_handle_t *handle);
esp_err_t bme280_deinit(bme280_handle_t handle);

esp_err_t bme280_configure(bme280_handle_t handle, const bme280_settings_t *settings);
esp_err_t bme280_set_mode(bme280_handle_t handle, bme280_mode_t mode);
esp_err_t bme280_get_mode(bme280_handle_t handle, bme280_mode_t *mode);
esp_err_t bme280_is_sampling(bme280_handle_t handle, bool *is_sampling);

esp_err_t bme280_read_raw(bme280_handle_t handle, int32_t *temperature, uint32_t *pressure, uint32_t *humidity);
esp_err_t bme280_read_float(bme280_handle_t handle, float *temperature, float *pressure, float *humidity);

esp_err_t bme280_power_on(app_device_handles_t *handles);
esp_err_t bme280_power_off(app_device_handles_t *handles);

#ifdef __cplusplus
}
#endif
