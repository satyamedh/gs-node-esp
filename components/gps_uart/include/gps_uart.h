#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <time.h>

#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/uart.h"

#include "gps_uart_types.h"
#include "app_devices.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Configuration parameters for the GPS UART reader component.
 */
typedef struct {
    uart_port_t port;              /*!< UART controller to use for the GPS module. */
    gpio_num_t tx_io_num;          /*!< GPIO number used for the UART TX signal. */
    gpio_num_t rx_io_num;          /*!< GPIO number used for the UART RX signal. */
    int baud_rate;                 /*!< Baud rate for the UART peripheral. */
    size_t driver_buffer_size;     /*!< Size of the RX buffer passed to uart_driver_install. */
    size_t task_buffer_size;       /*!< Size of the temporary buffer used by the reader task. */
    uint32_t task_stack_size;      /*!< Stack size (in bytes) allocated to the reader task. */
    UBaseType_t task_priority;     /*!< FreeRTOS task priority for the reader task. */
    uint32_t read_timeout_ms;      /*!< Timeout for uart_read_bytes calls, in milliseconds. */
} gps_uart_config_t;

typedef struct {
    bool has_fix;               /*!< True when the module reports a valid navigation fix. */
    bool has_position;          /*!< True when latitude/longitude fields contain fresh data. */
    double latitude_deg;        /*!< Latitude in decimal degrees (positive north). */
    double longitude_deg;       /*!< Longitude in decimal degrees (positive east). */
    bool has_altitude;          /*!< True when altitude_m is updated. */
    double altitude_m;          /*!< Altitude above mean sea level, metres. */
    bool has_speed;             /*!< True when speed_knots has been updated. */
    double speed_knots;         /*!< Ground speed in knots. */
    bool has_course;            /*!< True when course_deg has been updated. */
    double course_deg;          /*!< Course over ground in degrees. */
    bool has_timestamp;         /*!< True when timestamp reflects the latest fix time. */
    struct tm timestamp;        /*!< Timestamp from the navigation solution (UTC). */
    bool has_satellites;        /*!< True when satellites_used contains a fresh reading. */
    int satellites_used;        /*!< Number of satellites contributing to the fix. */
    uint64_t last_update_ms;    /*!< Time since boot (ms) when the fix was last refreshed. */
} gps_uart_fix_t;

/**
 * @brief Opaque handle returned after starting the GPS UART reader.
 */
/**
 * @brief Populate a configuration structure with sensible defaults.
 *
 * The defaults assume a GPS module connected to RX GPIO3 and TX GPIO14, running at 9600 baud
 * on UART1. Callers can override any field before invoking ::gps_uart_start.
 *
 * @param[out] config Pointer to the configuration structure to populate. Must not be NULL.
 */
void gps_uart_get_default_config(gps_uart_config_t *config);

/**
 * @brief Start the GPS UART reader task.
 *
 * @param[in] config Runtime configuration for the component. Must not be NULL.
 * @param[in,out] handles Shared device handles registry. May be NULL when no cross-component
 *                        interaction is required. The GPS handle field is updated on success.
 * @param[out] handle Optional pointer to receive an opaque handle for later shutdown. May be NULL
 *                    if the caller does not intend to stop the component.
 *
 * @return ESP_OK on success, or an error code describing the failure.
 */
esp_err_t gps_uart_start(const gps_uart_config_t *config,
                         app_device_handles_t *handles,
                         gps_uart_handle_t *handle);

/**
 * @brief Control the GPS module power rail.
 *
 * The GPS component must have been started with a shared handles registry that includes a
 * valid MCP23017 handle. If no expander handle is available the call returns ESP_ERR_INVALID_STATE.
 */
esp_err_t gps_uart_set_power(gps_uart_handle_t handle, bool enable);

/**
 * @brief Stop the GPS UART reader task and release associated resources.
 *
 * @param[in] handle Handle obtained from ::gps_uart_start. Must not be NULL.
 *
 * @return ESP_OK on success, or an error code describing the failure.
 */
esp_err_t gps_uart_stop(gps_uart_handle_t handle);

esp_err_t gps_uart_get_last_fix(gps_uart_handle_t handle, gps_uart_fix_t *out_fix);

esp_err_t gps_uart_get_last_zda(gps_uart_handle_t handle, struct tm *out_time, uint64_t *out_age_ms);

/**
 * @brief Disable the GPS power rail without requiring an active UART handle.
 *
 * Safe to invoke before ::gps_uart_start; the call becomes a no-op if the IO expander
 * is not yet initialised.
 */
esp_err_t gps_uart_shut_off(void);

/**
 * @brief Stop the GPS UART task if running and shut off the module power.
 */
esp_err_t gps_uart_turn_off(void);

#ifdef __cplusplus
}
#endif
