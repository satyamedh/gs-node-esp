#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "tca9548a.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DS3231_I2C_ADDRESS (0x68)

struct ds3231_context;
typedef struct ds3231_context *ds3231_handle_t;

typedef struct {
    uint8_t i2c_address;
    tca9548a_handle_t mux;
    tca9548a_channel_t mux_channel;
    bool keep_channel_enabled; /* true to leave the channel enabled on deinit */
} ds3231_config_t;

typedef struct {
    uint8_t seconds;         /* 0-59 */
    uint8_t minutes;         /* 0-59 */
    uint8_t hours;           /* 0-23 in 24h mode or 1-12 in 12h mode */
    bool use_12h_format;     /* true for 12-hour mode */
    bool is_pm;              /* valid when use_12h_format is true */
    uint8_t day_of_week;     /* 1-7 */
    uint8_t day;             /* 1-31 */
    uint8_t month;           /* 1-12 */
    bool century;            /* true when century bit should be set */
    uint8_t year;            /* 0-99 */
} ds3231_datetime_t;

typedef struct {
    bool match_seconds;      /* false => once per second */
    uint8_t seconds;         /* 0-59 */
    bool match_minutes;      /* false => ignore minutes */
    uint8_t minutes;         /* 0-59 */
    bool match_hours;        /* false => ignore hours */
    uint8_t hours;           /* 0-23 in 24h mode or 1-12 in 12h mode */
    bool use_12h_format;     /* true for 12-hour mode */
    bool is_pm;              /* only valid when use_12h_format is true */
    bool match_day;          /* false => ignore date/day */
    bool use_day_of_week;    /* true => day field is day of week */
    uint8_t day;             /* 1-31 or 1-7 depending on use_day_of_week */
} ds3231_alarm1_config_t;

typedef struct {
    bool match_minutes;      /* false => once per minute */
    uint8_t minutes;         /* 0-59 */
    bool match_hours;        /* false => ignore hours */
    uint8_t hours;           /* 0-23 in 24h mode or 1-12 in 12h mode */
    bool use_12h_format;     /* true for 12-hour mode */
    bool is_pm;              /* only valid when use_12h_format is true */
    bool match_day;          /* false => ignore date/day */
    bool use_day_of_week;    /* true => day field is day of week */
    uint8_t day;             /* 1-31 or 1-7 depending on use_day_of_week */
} ds3231_alarm2_config_t;

void ds3231_get_default_config(ds3231_config_t *config);

esp_err_t ds3231_init(const ds3231_config_t *config, ds3231_handle_t *handle);

esp_err_t ds3231_deinit(ds3231_handle_t handle);

esp_err_t ds3231_connect(ds3231_handle_t handle);

esp_err_t ds3231_disconnect(ds3231_handle_t handle);

esp_err_t ds3231_set_datetime(ds3231_handle_t handle, const ds3231_datetime_t *datetime);

esp_err_t ds3231_get_datetime(ds3231_handle_t handle, ds3231_datetime_t *datetime);

esp_err_t ds3231_configure_alarm1(ds3231_handle_t handle, const ds3231_alarm1_config_t *alarm);

esp_err_t ds3231_configure_alarm2(ds3231_handle_t handle, const ds3231_alarm2_config_t *alarm);

esp_err_t ds3231_get_alarm_flags(ds3231_handle_t handle, bool *alarm1_triggered, bool *alarm2_triggered);

esp_err_t ds3231_clear_alarm_flags(ds3231_handle_t handle, bool clear_alarm1, bool clear_alarm2);

#ifdef __cplusplus
}
#endif
