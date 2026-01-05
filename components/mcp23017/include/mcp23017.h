#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Runtime configuration for the MCP23017 component.
 */
typedef struct {
    uint8_t i2c_address;    /*!< 7-bit I2C address of the MCP23017 (default 0x20). */
    uint16_t direction_mask;/*!< 1 to configure pin as input, 0 as output (bit 0 == GPA0). */
    uint16_t pullup_mask;   /*!< Pull-up enable mask for inputs (1 enables pull-up). */
} mcp23017_config_t;

/**
 * @brief Opaque handle referencing an MCP23017 instance.
 */
typedef struct mcp23017_context *mcp23017_handle_t;

/**
 * @brief Helper macro to generate a mask for GPIOA pins.
 */
#define MCP23017_PIN_GPA(pin)   (uint16_t)(1u << (pin))

/**
 * @brief Helper macro to generate a mask for GPIOB pins.
 */
#define MCP23017_PIN_GPB(pin)   (uint16_t)(1u << ((pin) + 8))

/**
 * @brief Populate a configuration structure with sensible defaults.
 *
 * Defaults target address 0x20, all pins as inputs with pull-ups disabled.
 *
 * @param[out] config Configuration structure to populate. Must not be NULL.
 */
void mcp23017_get_default_config(mcp23017_config_t *config);

/**
 * @brief Initialise the MCP23017 and apply the requested GPIO direction/pull-up settings.
 *
 * This component uses the shared I2C bus provided by the i2c_handler component.
 *
 * @param[in] config Initial configuration parameters. Must not be NULL.
 *
 * @return ESP_OK on success or an error code on failure.
 */
esp_err_t mcp23017_init(const mcp23017_config_t *config, mcp23017_handle_t *handle);

/**
 * @brief Release resources associated with an MCP23017 handle.
 */
esp_err_t mcp23017_deinit(mcp23017_handle_t handle);

/**
 * @brief Read the current logic level of all GPIOs.
 *
 * @param[out] value Pointer receiving the 16-bit GPIO state (bit 0 == GPA0, bit 8 == GPB0).
 *
 * @return ESP_OK on success or an error code on failure.
 */
esp_err_t mcp23017_read_gpio(mcp23017_handle_t handle, uint16_t *value);

/**
 * @brief Drive the GPIO outputs using the provided 16-bit value.
 *
 * Pins configured as inputs remain unaffected.
 *
 * @param[in] value 16-bit value to write (bit 0 == GPA0, bit 8 == GPB0).
 *                 Use MCP23017_PIN_GPA/B helpers to target specific pins.
 *
 * @return ESP_OK on success or an error code on failure.
 */
esp_err_t mcp23017_write_gpio(mcp23017_handle_t handle, uint16_t value);

/* Update only the selected GPIO output bits; inputs are left untouched. */
esp_err_t mcp23017_write_gpio_mask(mcp23017_handle_t handle, uint16_t mask,
                       uint16_t value, bool *changed);

typedef struct {
    uint16_t enabled_mask;        /* Pins that should trigger interrupts (1 = enabled). */
    uint16_t compare_mask;        /* Pins that compare against DEFVAL (INTCON = 1). */
    uint16_t default_value_mask;  /* Default comparison levels used when compare_mask bit is set. */
    bool mirror;                  /* Mirror INTA/INTB outputs. */
    bool open_drain;              /* Drive INT outputs as open-drain (ODR = 1). */
    bool active_high;             /* When not open-drain, set INT polarity high. */
} mcp23017_interrupt_config_t;

typedef enum {
    MCP23017_INTERRUPT_MODE_CHANGE = 0, /* Trigger when the pin toggles from its previous state. */
    MCP23017_INTERRUPT_MODE_COMPARE     /* Trigger when the pin differs from DEFVAL. */
} mcp23017_interrupt_mode_t;

typedef struct {
    uint16_t flags;        /* Bitmask of pins that triggered (bit 0 = GPA0, bit 8 = GPB0). */
    uint16_t captured;     /* Latched port value at the time of the interrupt. */
} mcp23017_interrupt_status_t;

/* Configure interrupt behaviour, including enable mask and INT pin characteristics. */
esp_err_t mcp23017_configure_interrupts(mcp23017_handle_t handle,
                       const mcp23017_interrupt_config_t *config);

/* Initialise the interrupt controller with common IOCON defaults (no pins enabled yet). */
esp_err_t mcp23017_interrupt_init(mcp23017_handle_t handle,
                                  bool mirror_lines,
                                  bool open_drain,
                                  bool active_high);

/* Enable interrupt-on-change for the selected pins (pins must be inputs). */
esp_err_t mcp23017_interrupt_enable(mcp23017_handle_t handle, uint16_t mask);

/* Disable interrupt-on-change for the selected pins. */
esp_err_t mcp23017_interrupt_disable(mcp23017_handle_t handle, uint16_t mask);

/* Disable interrupt-on-change for all pins. */
esp_err_t mcp23017_interrupt_disable_all(mcp23017_handle_t handle);

/* Configure the interrupt trigger mode for the specified pins and enable them. */
esp_err_t mcp23017_interrupt_configure_pins(mcp23017_handle_t handle,
                                            uint16_t mask,
                                            mcp23017_interrupt_mode_t mode,
                                            uint16_t defval_mask);

/* Read the interrupt flag register (bits set indicate which pins triggered). */
esp_err_t mcp23017_read_interrupt_flags(mcp23017_handle_t handle, uint16_t *flags);

/* Read the captured pin state at the moment the interrupt fired. */
esp_err_t mcp23017_read_interrupt_capture(mcp23017_handle_t handle, uint16_t *captured_value);

/* Obtain both the flag and captured value atomically to service an ISR. */
esp_err_t mcp23017_interrupt_get_status(mcp23017_handle_t handle,
                                        mcp23017_interrupt_status_t *status);

#ifdef __cplusplus
}
#endif
