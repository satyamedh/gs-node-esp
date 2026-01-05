#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "app_devices.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PACKETS_PAYLOAD_SENSOR_DATA_VERSION (1u)

/* Environment measurement validity flags */
enum {
    PACKETS_PAYLOAD_ENV_FLAG_TEMPERATURE = 1u << 0,
    PACKETS_PAYLOAD_ENV_FLAG_PRESSURE    = 1u << 1,
    PACKETS_PAYLOAD_ENV_FLAG_HUMIDITY    = 1u << 2,
};

/* Light measurement validity flags */
enum {
    PACKETS_PAYLOAD_LIGHT_FLAG_RAW = 1u << 0,
    PACKETS_PAYLOAD_LIGHT_FLAG_LUX = 1u << 1,
};

typedef struct {
    uint16_t year;        /* Four-digit year (e.g. 2025). */
    uint8_t month;        /* 1-12 */
    uint8_t day;          /* 1-31 */
    uint8_t hour;         /* 0-23 */
    uint8_t minute;       /* 0-59 */
    uint8_t second;       /* 0-59 */
    uint8_t day_of_week;  /* 1-7 (DS3231 convention). */
} packets_payload_rtc_t;

typedef struct {
    uint8_t data_flags;               /* PACKETS_PAYLOAD_ENV_FLAG_* bits */
    int16_t temperature_c_centi;      /* Temperature in centi-degrees Celsius. */
    uint32_t pressure_pa;             /* Pressure in Pascals. */
    uint16_t humidity_percent_centi;  /* Relative humidity in centi-percent. */
} packets_payload_environment_t;

typedef struct {
    uint8_t data_flags;          /* PACKETS_PAYLOAD_LIGHT_FLAG_* bits */
    uint16_t als_raw;            /* Raw ALS count. */
    uint32_t lux_milli;          /* Ambient light in milli-lux. */
} packets_payload_light_t;

#define PACKETS_PAYLOAD_ADC_MAX_CHANNELS (4u)

typedef struct {
    uint8_t channel_count;                           /* Number of populated entries. */
    int16_t channel_millivolts[PACKETS_PAYLOAD_ADC_MAX_CHANNELS];
} packets_payload_adc_t;

enum {
    PACKETS_PAYLOAD_CHARGER_STATUS_CHARGING_ENABLED = 1u << 0,
    PACKETS_PAYLOAD_CHARGER_STATUS_VBUS_PRESENT     = 1u << 1,
    PACKETS_PAYLOAD_CHARGER_STATUS_AC1_PRESENT      = 1u << 2,
    PACKETS_PAYLOAD_CHARGER_STATUS_AC2_PRESENT      = 1u << 3,
};

typedef struct {
    int16_t battery_current_ma;  /* Positive == charging. */
    uint16_t input_current_ma;
    uint16_t vbus_mv;
    uint16_t vbat_mv;
    uint16_t vsys_mv;
    uint8_t status_flags;        /* PACKETS_PAYLOAD_CHARGER_STATUS_* bits. */
    uint8_t reserved;            /* Reserved for future use, set to zero. */
} packets_payload_charger_t;

enum {
    PACKETS_PAYLOAD_GPS_FLAG_FIX        = 1u << 0,
    PACKETS_PAYLOAD_GPS_FLAG_POSITION   = 1u << 1,
    PACKETS_PAYLOAD_GPS_FLAG_ALTITUDE   = 1u << 2,
    PACKETS_PAYLOAD_GPS_FLAG_SPEED      = 1u << 3,
    PACKETS_PAYLOAD_GPS_FLAG_COURSE     = 1u << 4,
    PACKETS_PAYLOAD_GPS_FLAG_TIMESTAMP  = 1u << 5,
    PACKETS_PAYLOAD_GPS_FLAG_SATELLITES = 1u << 6,
};

typedef struct {
    uint8_t fix_flags;          /* PACKETS_PAYLOAD_GPS_FLAG_* bits. */
    int32_t latitude_e7;        /* Latitude scaled by 1e7 degrees. */
    int32_t longitude_e7;       /* Longitude scaled by 1e7 degrees. */
    int32_t altitude_mm;        /* Altitude in millimetres. */
    uint32_t speed_centi_knots; /* Ground speed in centi-knots. */
    uint16_t course_centi_deg;  /* Course over ground in centi-degrees. */
    uint16_t timestamp_year;    /* UTC year when timestamp valid. */
    uint8_t timestamp_month;    /* 1-12 */
    uint8_t timestamp_day;      /* 1-31 */
    uint8_t timestamp_hour;     /* 0-23 */
    uint8_t timestamp_minute;   /* 0-59 */
    uint8_t timestamp_second;   /* 0-59 */
    uint8_t satellites_used;    /* Satellites contributing to the fix. */
    uint64_t last_update_ms;    /* Milliseconds since boot for latest fix. */
} packets_payload_gps_t;

typedef struct {
    uint8_t charger_flag0;
    uint8_t charger_flag1;
    uint8_t charger_flag2;
    uint8_t charger_flag3;
    uint8_t fault_flag0;
    uint8_t fault_flag1;
} packets_payload_charger_flags_t;

typedef struct {
    uint16_t flags;
    uint16_t captured;
} packets_payload_expander_snapshot_t;

typedef struct {
    uint8_t version;
    bool has_rtc;
    packets_payload_rtc_t rtc;
    bool has_environment;
    packets_payload_environment_t environment;
    bool has_light;
    packets_payload_light_t light;
    bool has_adc;
    packets_payload_adc_t adc;
    bool has_charger;
    packets_payload_charger_t charger;
    bool has_gps;
    packets_payload_gps_t gps;
    bool has_charger_flags;
    packets_payload_charger_flags_t charger_flags;
    bool has_expander_snapshot;
    packets_payload_expander_snapshot_t expander_snapshot;
} packets_payload_sensor_data_t;

void packets_payload_sensor_data_init(packets_payload_sensor_data_t *payload);

esp_err_t packets_payload_sensor_data_collect(app_device_handles_t *handles,
                                              packets_payload_sensor_data_t *payload);

esp_err_t packets_payload_sensor_data_serialize(const packets_payload_sensor_data_t *payload,
                                                uint8_t *buffer,
                                                size_t buffer_size,
                                                size_t *used_bytes);

esp_err_t packets_payload_sensor_data_deserialize(packets_payload_sensor_data_t *payload,
                                                  const uint8_t *buffer,
                                                  size_t buffer_length);

#ifdef __cplusplus
}
#endif
