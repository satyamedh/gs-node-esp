#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BQ25798_I2C_ADDRESS (0x6B)

typedef enum {
	BQ25798_WATCHDOG_DISABLED = 0,
	BQ25798_WATCHDOG_0_5_S = 1,
	BQ25798_WATCHDOG_1_S = 2,
	BQ25798_WATCHDOG_2_S = 3,
	BQ25798_WATCHDOG_20_S = 4,
	BQ25798_WATCHDOG_40_S = 5,
	BQ25798_WATCHDOG_80_S = 6,
	BQ25798_WATCHDOG_160_S = 7,
} bq25798_watchdog_timeout_t;

typedef struct {
	uint8_t i2c_address;                    /* 7-bit I2C address, defaults to 0x6B. */
	bq25798_watchdog_timeout_t watchdog_timeout_select; /* Watchdog timeout selection. */
	uint32_t feed_margin_ms;                /* Milliseconds subtracted from timeout before feeding. */
	uint16_t watchdog_task_stack;           /* Watchdog task stack size in bytes. */
	UBaseType_t watchdog_task_priority;     /* FreeRTOS priority for watchdog task. */
	const char *watchdog_task_name;         /* Optional name for watchdog task. */
} bq25798_config_t;

#define BQ25798_CHARGER_FLAG1_ICO_DONE (1u << 6)

/* Populate a configuration structure with component defaults. */
void bq25798_get_default_config(bq25798_config_t *config);

/* Initialise the charger driver and start watchdog maintenance. */
esp_err_t bq25798_init(const bq25798_config_t *config);

esp_err_t bq25798_deinit(void);

bool bq25798_is_initialised(void);

/* Return the current watchdog feed period in milliseconds (after margin). */
uint32_t bq25798_get_watchdog_period_ms(void);

/* Return the configured watchdog timeout selection enum. */
bq25798_watchdog_timeout_t bq25798_get_watchdog_timeout_select(void);

/* Manually feed the watchdog if needed outside the periodic task. */
esp_err_t bq25798_force_watchdog_kick(void);

/* Enable or disable the charger ADC block. */
esp_err_t bq25798_set_adc_enabled(bool enable);

/* Program the minimum system voltage (VSYSMIN) in millivolts. */
esp_err_t bq25798_set_min_system_voltage_mv(uint16_t voltage_mv);

/* Read back the effective minimum system voltage (VSYSMIN) in millivolts. */
esp_err_t bq25798_get_min_system_voltage_mv(uint16_t *voltage_mv);

/* Read the signed battery current in milliamperes (positive = charging). */
esp_err_t bq25798_read_battery_current_ma(int16_t *current_ma);

/* Read the input bus current in milliamperes. */
esp_err_t bq25798_read_input_current_ma(uint16_t *current_ma);

/* Read the input voltage (VBUS) in millivolts. */
esp_err_t bq25798_read_vbus_voltage_mv(uint16_t *voltage_mv);

/* Read the battery voltage in millivolts. */
esp_err_t bq25798_read_vbat_voltage_mv(uint16_t *voltage_mv);

/* Read the system voltage in millivolts. */
esp_err_t bq25798_read_vsys_voltage_mv(uint16_t *voltage_mv);

typedef enum {
	BQ25798_ICO_STATUS_DISABLED = 0,
	BQ25798_ICO_STATUS_IN_PROGRESS = 1,
	BQ25798_ICO_STATUS_COMPLETE = 2,
	BQ25798_ICO_STATUS_RESERVED = 3,
} bq25798_ico_status_t;

typedef struct {
	uint8_t charger_flag0;
	uint8_t charger_flag1;
	uint8_t charger_flag2;
	uint8_t charger_flag3;
	uint8_t fault_flag0;
	uint8_t fault_flag1;
} bq25798_interrupt_flags_t;

typedef struct {
	bool vbus_present;
	bool ac1_present;
	bool ac2_present;
} bq25798_input_status_t;

/* Enable or disable the Input Current Optimiser. */
esp_err_t bq25798_set_ico_enabled(bool enable);

/* Force the ICO algorithm to start (EN_ICO must already be set). */
esp_err_t bq25798_force_ico(void);

/* Obtain the current ICO status bits. */
esp_err_t bq25798_get_ico_status(bq25798_ico_status_t *status);

/* Query whether the ICO completion flag is asserted. */
esp_err_t bq25798_get_ico_flag(bool *flag_set);

/* Clear the ICO completion flag by writing 1 to the flag bit. */
esp_err_t bq25798_clear_ico_flag(void);

/* Read the optimised input current limit in milliamperes (10 mA LSB). */
esp_err_t bq25798_read_ico_current_limit_ma(uint16_t *current_limit_ma);

/* Snapshot the charger and fault flag registers (0x22-0x27). */
esp_err_t bq25798_read_interrupt_flags(bq25798_interrupt_flags_t *flags);

/* Obtain the current input source presence status bits. */
esp_err_t bq25798_get_input_status(bq25798_input_status_t *status);

/* Enable or disable charging via EN_CHG bit. */
esp_err_t bq25798_set_charging_enabled(bool enable);

/* Query whether EN_CHG is currently asserted. */
esp_err_t bq25798_get_charging_enabled(bool *enabled);

/* Force the charger into shutdown (SDRV_CTRL = 0b01). */
esp_err_t bq25798_enter_shutdown_mode(void);

#ifdef __cplusplus
}
#endif
