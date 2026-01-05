#pragma once

#include <stdbool.h>

#include "esp_err.h"
#include "mcp23017.h"
#include "tca9548a.h"
#include "ds3231.h"
#include "veml7700.h"
#include "bq25798.h"
#include "sx126x_hal_esp32.h"

#ifndef BME280_HANDLE_T_DEFINED
#define BME280_HANDLE_T_DEFINED
struct bme280_context;
typedef struct bme280_context *bme280_handle_t;
#endif

#ifndef ADS1115_HANDLE_T_DEFINED
#define ADS1115_HANDLE_T_DEFINED
struct ads1115_context;
typedef struct ads1115_context *ads1115_handle_t;
#endif

#ifndef GPS_UART_HANDLE_T_DEFINED
#define GPS_UART_HANDLE_T_DEFINED
struct gps_uart_context;
typedef struct gps_uart_context *gps_uart_handle_t;
#endif

#ifdef __cplusplus
extern "C" {
#endif

struct app_device_handles {
    tca9548a_handle_t tca9548a;
    ds3231_handle_t ds3231;
    veml7700_handle_t veml7700;
    bme280_handle_t bme280;
    ads1115_handle_t ads1115;
    mcp23017_handle_t mcp23017;
    gps_uart_handle_t gps_uart;
    sx126x_hal_esp32_ctx_t *sx126x_hal_ctx;
    mcp23017_interrupt_status_t last_mcp23017_int;
    bq25798_interrupt_flags_t last_bq25798_flags;
};

#ifndef APP_DEVICE_HANDLES_T_DEFINED
#define APP_DEVICE_HANDLES_T_DEFINED
typedef struct app_device_handles app_device_handles_t;
#endif

typedef enum {
    APP_TCA9548A_CHANNEL_BME280 = TCA9548A_CHANNEL_0,
    APP_TCA9548A_CHANNEL_ADS1115 = TCA9548A_CHANNEL_1,
    APP_TCA9548A_CHANNEL_DS3231 = TCA9548A_CHANNEL_2,
    APP_TCA9548A_CHANNEL_VEML7700 = TCA9548A_CHANNEL_3,
} app_tca9548a_channel_t;

#define APP_TCA9548A_MASK_BME280   tca9548a_channel_to_mask(APP_TCA9548A_CHANNEL_BME280)
#define APP_TCA9548A_MASK_ADS1115  tca9548a_channel_to_mask(APP_TCA9548A_CHANNEL_ADS1115)
#define APP_TCA9548A_MASK_DS3231   tca9548a_channel_to_mask(APP_TCA9548A_CHANNEL_DS3231)
#define APP_TCA9548A_MASK_VEML7700 tca9548a_channel_to_mask(APP_TCA9548A_CHANNEL_VEML7700)

app_device_handles_t *app_device_handles_get(void);
void app_device_handles_clear(app_device_handles_t *handles);

#ifdef __cplusplus
}
#endif
