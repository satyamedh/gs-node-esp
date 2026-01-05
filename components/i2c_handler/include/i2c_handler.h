#pragma once

#include <stdbool.h>

#include "esp_err.h"
#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Configuration structure for the shared I2C bus handler.
 */
typedef struct {
    i2c_port_t port;                /*!< I2C controller port to use. */
    gpio_num_t sda_io_num;          /*!< SDA GPIO number. */
    gpio_num_t scl_io_num;          /*!< SCL GPIO number. */
    bool sda_pullup_en;             /*!< Enable internal pull-up on SDA. */
    bool scl_pullup_en;             /*!< Enable internal pull-up on SCL. */
    uint32_t clk_speed_hz;          /*!< Bus clock speed in Hertz. */
    size_t rx_buffer_size;          /*!< RX buffer size passed to i2c_driver_install. */
    size_t tx_buffer_size;          /*!< TX buffer size passed to i2c_driver_install. */
    int intr_flags;                 /*!< Interrupt allocation flags. */
    TickType_t acquire_timeout_ticks; /*!< Default block time when acquiring the bus. */
} i2c_handler_config_t;

/**
 * @brief Populate a configuration structure with the component defaults.
 *
 * Values are derived from menuconfig options but can be overridden at runtime
 * before calling ::i2c_handler_init.
 */
void i2c_handler_get_config_defaults(i2c_handler_config_t *config);

/**
 * @brief Initialise the shared I2C bus using the provided configuration.
 *
 * @param config Pointer to the configuration structure. Must not be NULL.
 * @return ESP_OK on success, error code otherwise.
 */
esp_err_t i2c_handler_init(const i2c_handler_config_t *config);

/**
 * @brief Free the shared I2C bus resources.
 */
esp_err_t i2c_handler_deinit(void);

/**
 * @brief Obtain the I2C port number managed by the handler.
 *
 * @return The configured I2C port, or I2C_NUM_MAX if the handler is not initialised.
 */
i2c_port_t i2c_handler_get_port(void);

/**
 * @brief Acquire exclusive access to the bus.
 *
 * @param ticks_to_wait Maximum ticks to wait. Pass 0 to use the handler default.
 * @return ESP_OK if ownership is granted, ESP_ERR_TIMEOUT if the mutex could not be
 *         taken within the allotted time, or ESP_ERR_INVALID_STATE if the handler
 *         has not been initialised.
 */
esp_err_t i2c_handler_acquire_bus(TickType_t ticks_to_wait);

/**
 * @brief Release ownership of the bus.
 */
void i2c_handler_release_bus(void);

/**
 * @brief Submit an I2C command link to the shared bus.
 *
 * This is a thin wrapper around ::i2c_master_cmd_begin that automatically uses the
 * configured port.
 *
 * @param cmd I2C command handle prepared via ::i2c_cmd_link_create.
 * @param ticks_to_wait Completion timeout in ticks. Pass 0 to use the handler default.
 */
esp_err_t i2c_handler_cmd_begin(i2c_cmd_handle_t cmd, TickType_t ticks_to_wait);

/**
 * @brief Retrieve the default timeout used by the handler.
 */
TickType_t i2c_handler_get_default_timeout(void);

#ifdef __cplusplus
}
#endif
