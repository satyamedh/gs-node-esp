#include "packets_payload_sensor_data.h"

#include <math.h>
#include <string.h>
#include <limits.h>

#include "ads1115.h"
#include "bme280.h"
#include "bq25798.h"
#include "ds3231.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gps_uart.h"
#include "veml7700.h"

static const char *TAG = "packets_payload_sensor";

enum {
    PACKETS_FIELD_RTC = 0x01,
    PACKETS_FIELD_ENVIRONMENT = 0x02,
    PACKETS_FIELD_LIGHT = 0x03,
    PACKETS_FIELD_ADC = 0x04,
    PACKETS_FIELD_CHARGER = 0x05,
    PACKETS_FIELD_GPS = 0x06,
    PACKETS_FIELD_CHARGER_FLAGS = 0x07,
    PACKETS_FIELD_EXPANDER_SNAPSHOT = 0x08,
};

#define PACKETS_FIELD_RTC_LENGTH              (8u)
#define PACKETS_FIELD_ENVIRONMENT_LENGTH      (9u)
#define PACKETS_FIELD_LIGHT_LENGTH            (7u)
#define PACKETS_FIELD_CHARGER_LENGTH          (12u)
#define PACKETS_FIELD_GPS_LENGTH              (35u)
#define PACKETS_FIELD_CHARGER_FLAGS_LENGTH    (6u)
#define PACKETS_FIELD_EXPANDER_LENGTH         (4u)

static inline void write_u16_le(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFFu);
    dst[1] = (uint8_t)((value >> 8) & 0xFFu);
}

static inline uint16_t read_u16_le(const uint8_t *src)
{
    return (uint16_t)(src[0]) | (uint16_t)(src[1] << 8);
}

static inline void write_u32_le(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value & 0xFFu);
    dst[1] = (uint8_t)((value >> 8) & 0xFFu);
    dst[2] = (uint8_t)((value >> 16) & 0xFFu);
    dst[3] = (uint8_t)((value >> 24) & 0xFFu);
}

static inline uint32_t read_u32_le(const uint8_t *src)
{
    return (uint32_t)src[0] |
           ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) |
           ((uint32_t)src[3] << 24);
}

static inline void write_u64_le(uint8_t *dst, uint64_t value)
{
    for (size_t i = 0; i < 8; ++i) {
        dst[i] = (uint8_t)((value >> (8u * i)) & 0xFFu);
    }
}

static inline uint64_t read_u64_le(const uint8_t *src)
{
    uint64_t value = 0;
    for (size_t i = 0; i < 8; ++i) {
        value |= ((uint64_t)src[i] << (8u * i));
    }
    return value;
}

static inline int16_t clamp_int32_to_int16(int32_t value)
{
    if (value > INT16_MAX) {
        return INT16_MAX;
    }
    if (value < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)value;
}

static inline int32_t clamp_ll_to_int32(long long value)
{
    if (value > (long long)INT32_MAX) {
        return INT32_MAX;
    }
    if (value < (long long)INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)value;
}

static esp_err_t record_first_error(esp_err_t current, esp_err_t candidate)
{
    if (current == ESP_OK && candidate != ESP_OK) {
        return candidate;
    }
    return current;
}

void packets_payload_sensor_data_init(packets_payload_sensor_data_t *payload)
{
    if (payload == NULL) {
        return;
    }

    memset(payload, 0, sizeof(*payload));
    payload->version = PACKETS_PAYLOAD_SENSOR_DATA_VERSION;
}

static void zero_rtc(packets_payload_sensor_data_t *payload)
{
    payload->has_rtc = true;
    memset(&payload->rtc, 0, sizeof(payload->rtc));
}

static void zero_environment(packets_payload_sensor_data_t *payload)
{
    payload->has_environment = true;
    payload->environment.data_flags = 0;
    payload->environment.temperature_c_centi = 0;
    payload->environment.pressure_pa = 0;
    payload->environment.humidity_percent_centi = 0;
}

static void zero_light(packets_payload_sensor_data_t *payload)
{
    payload->has_light = true;
    payload->light.data_flags = 0;
    payload->light.als_raw = 0;
    payload->light.lux_milli = 0;
}

static void zero_adc(packets_payload_sensor_data_t *payload)
{
    payload->has_adc = true;
    payload->adc.channel_count = PACKETS_PAYLOAD_ADC_MAX_CHANNELS;
    memset(payload->adc.channel_millivolts, 0, sizeof(payload->adc.channel_millivolts));
}

static void zero_charger(packets_payload_sensor_data_t *payload)
{
    payload->has_charger = true;
    memset(&payload->charger, 0, sizeof(payload->charger));
}

static void zero_gps(packets_payload_sensor_data_t *payload)
{
    payload->has_gps = true;
    memset(&payload->gps, 0, sizeof(payload->gps));
}

static esp_err_t collect_rtc(app_device_handles_t *handles, packets_payload_sensor_data_t *payload)
{
    if (handles->ds3231 == NULL) {
        return ESP_OK;
    }

    zero_rtc(payload);

    ds3231_datetime_t rtc_time = {0};
    esp_err_t err = ds3231_get_datetime(handles->ds3231, &rtc_time);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "RTC read failed: %s", esp_err_to_name(err));
        return ESP_OK;
    }

    uint8_t hours24 = rtc_time.hours;
    if (rtc_time.use_12h_format) {
        hours24 %= 12u;
        if (rtc_time.is_pm) {
            hours24 = (uint8_t)((hours24 + 12u) % 24u);
        }
        if (!rtc_time.is_pm && rtc_time.hours == 12u) {
            hours24 = 0u;
        }
    }

    payload->rtc.year = (uint16_t)(2000u + rtc_time.year + (rtc_time.century ? 100u : 0u));
    payload->rtc.month = rtc_time.month;
    payload->rtc.day = rtc_time.day;
    payload->rtc.hour = hours24;
    payload->rtc.minute = rtc_time.minutes;
    payload->rtc.second = rtc_time.seconds;
    payload->rtc.day_of_week = rtc_time.day_of_week;

    return ESP_OK;
}

static esp_err_t wait_for_bme_sampling(bme280_handle_t handle)
{
    bool sampling = true;
    const TickType_t poll_delay = pdMS_TO_TICKS(5);
    const int max_attempts = 200;

    for (int attempt = 0; attempt < max_attempts; ++attempt) {
        esp_err_t err = bme280_is_sampling(handle, &sampling);
        if (err != ESP_OK) {
            return err;
        }
        if (!sampling) {
            return ESP_OK;
        }
        vTaskDelay(poll_delay);
    }

    return ESP_ERR_TIMEOUT;
}

static esp_err_t collect_environment(app_device_handles_t *handles, packets_payload_sensor_data_t *payload)
{
    if (handles->bme280 == NULL) {
        return ESP_OK;
    }

    zero_environment(payload);

    bool powered = false;
    esp_err_t status = bme280_power_on(handles);
    if (status != ESP_OK) {
        ESP_LOGW(TAG, "BME280 power on failed: %s", esp_err_to_name(status));
        return ESP_OK;
    }
    powered = true;

    vTaskDelay(pdMS_TO_TICKS(10));

    status = bme280_set_mode(handles->bme280, BME280_MODE_FORCED);
    if (status != ESP_OK) {
        ESP_LOGW(TAG, "BME280 mode set failed: %s", esp_err_to_name(status));
        goto cleanup;
    }

    status = wait_for_bme_sampling(handles->bme280);
    if (status != ESP_OK) {
        ESP_LOGW(TAG, "BME280 measurement timeout: %s", esp_err_to_name(status));
        goto cleanup;
    }

    float temperature_c = 0.0f;
    float pressure_pa = 0.0f;
    float humidity_percent = -1.0f;
    status = bme280_read_float(handles->bme280, &temperature_c, &pressure_pa, &humidity_percent);
    if (status != ESP_OK) {
        ESP_LOGW(TAG, "BME280 read failed: %s", esp_err_to_name(status));
        goto cleanup;
    }

    long temp_scaled = lroundf(temperature_c * 100.0f);
    payload->environment.temperature_c_centi = clamp_int32_to_int16((int32_t)temp_scaled);
    payload->environment.data_flags |= PACKETS_PAYLOAD_ENV_FLAG_TEMPERATURE;

    long pressure_scaled = lroundf(pressure_pa);
    if (pressure_scaled < 0) {
        pressure_scaled = 0;
    }
    payload->environment.pressure_pa = (uint32_t)pressure_scaled;
    payload->environment.data_flags |= PACKETS_PAYLOAD_ENV_FLAG_PRESSURE;

    if (humidity_percent >= 0.0f) {
        long humidity_scaled = lroundf(humidity_percent * 100.0f);
        if (humidity_scaled < 0) {
            humidity_scaled = 0;
        }
        if (humidity_scaled > 10000) {
            humidity_scaled = 10000;
        }
        payload->environment.humidity_percent_centi = (uint16_t)humidity_scaled;
        payload->environment.data_flags |= PACKETS_PAYLOAD_ENV_FLAG_HUMIDITY;
    }

cleanup:
    (void)bme280_set_mode(handles->bme280, BME280_MODE_SLEEP);

    if (powered) {
        esp_err_t power_err = bme280_power_off(handles);
        if (power_err != ESP_OK) {
            ESP_LOGW(TAG, "BME280 power off failed: %s", esp_err_to_name(power_err));
        }
    }

    if (status != ESP_OK) {
        zero_environment(payload);
    }

    return ESP_OK;
}

static esp_err_t wait_for_ads_conversion(ads1115_handle_t handle)
{
    const TickType_t poll_delay = pdMS_TO_TICKS(1);
    const int max_attempts = 100;

    for (int attempt = 0; attempt < max_attempts; ++attempt) {
        bool ready = false;
        esp_err_t err = ads1115_get_conversion_state(handle, &ready);
        if (err != ESP_OK) {
            return err;
        }
        if (ready) {
            return ESP_OK;
        }
        vTaskDelay(poll_delay);
    }

    return ESP_ERR_TIMEOUT;
}

static esp_err_t collect_adc(app_device_handles_t *handles, packets_payload_sensor_data_t *payload)
{
    if (handles->ads1115 == NULL) {
        return ESP_OK;
    }

    zero_adc(payload);

    bool success = true;
    bool powered = false;
    esp_err_t err = ads1115_power_on(handles);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "ADS1115 power on failed: %s", esp_err_to_name(err));
        return ESP_OK;
    }
    powered = true;

    vTaskDelay(pdMS_TO_TICKS(5));

    ads1115_settings_t settings;
    ads1115_get_default_settings(&settings);
    settings.mode = ADS1115_MODE_SINGLE_SHOT;
    settings.pga = ADS1115_PGA_FSR_4_096V;
    err = ads1115_configure(handles->ads1115, &settings);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "ADS1115 configure failed: %s", esp_err_to_name(err));
        success = false;
        goto cleanup;
    }

    const ads1115_mux_t muxes[PACKETS_PAYLOAD_ADC_MAX_CHANNELS] = {
        ADS1115_MUX_SINGLE_AIN0,
        ADS1115_MUX_SINGLE_AIN1,
        ADS1115_MUX_SINGLE_AIN2,
        ADS1115_MUX_SINGLE_AIN3,
    };

    for (size_t i = 0; i < PACKETS_PAYLOAD_ADC_MAX_CHANNELS; ++i) {
        err = ads1115_start_single_shot(handles->ads1115, muxes[i]);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "ADS1115 start failed on channel %u: %s", (unsigned)i, esp_err_to_name(err));
            success = false;
            break;
        }

        err = wait_for_ads_conversion(handles->ads1115);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "ADS1115 conversion timeout on channel %u: %s", (unsigned)i, esp_err_to_name(err));
            success = false;
            break;
        }

        int16_t raw = 0;
        err = ads1115_read_conversion(handles->ads1115, &raw);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "ADS1115 read failed on channel %u: %s", (unsigned)i, esp_err_to_name(err));
            success = false;
            break;
        }

        int32_t mv = (int32_t)raw * 4096 / 32768;
        payload->adc.channel_millivolts[i] = clamp_int32_to_int16(mv);
    }

cleanup:
    if (powered) {
        esp_err_t power_err = ads1115_power_off(handles);
        if (power_err != ESP_OK) {
            ESP_LOGW(TAG, "ADS1115 power off failed: %s", esp_err_to_name(power_err));
        }
    }

    if (!success) {
        zero_adc(payload);
    }

    return ESP_OK;
}

static esp_err_t collect_light(app_device_handles_t *handles, packets_payload_sensor_data_t *payload)
{
    if (handles->veml7700 == NULL) {
        return ESP_OK;
    }

    zero_light(payload);

    bool connected = false;
    bool powered = false;

    esp_err_t err = veml7700_connect(handles->veml7700);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "VEML7700 connect failed: %s", esp_err_to_name(err));
        return ESP_OK;
    }
    connected = true;

    err = veml7700_power_on(handles->veml7700);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "VEML7700 power on failed: %s", esp_err_to_name(err));
        goto cleanup;
    }
    powered = true;

    vTaskDelay(pdMS_TO_TICKS(125));

    uint16_t als_raw = 0;
    err = veml7700_read_als_raw(handles->veml7700, &als_raw);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "VEML7700 read failed: %s", esp_err_to_name(err));
        goto cleanup;
    }

    payload->has_light = true;
    payload->light.data_flags = PACKETS_PAYLOAD_LIGHT_FLAG_RAW | PACKETS_PAYLOAD_LIGHT_FLAG_LUX;
    payload->light.als_raw = als_raw;

    uint32_t lux_times_576 = (uint32_t)als_raw * 576u;
    uint32_t lux_milli = (lux_times_576 + 5u) / 10u;
    payload->light.lux_milli = lux_milli;

cleanup:
    if (powered) {
        esp_err_t power_err = veml7700_power_off(handles->veml7700);
        if (power_err != ESP_OK) {
            ESP_LOGW(TAG, "VEML7700 power off failed: %s", esp_err_to_name(power_err));
        }
    }
    if (connected) {
        esp_err_t disconnect_err = veml7700_disconnect(handles->veml7700);
        if (disconnect_err != ESP_OK) {
            ESP_LOGW(TAG, "VEML7700 disconnect failed: %s", esp_err_to_name(disconnect_err));
        }
    }

    if (err != ESP_OK) {
        zero_light(payload);
    }

    return ESP_OK;
}

static esp_err_t collect_charger(packets_payload_sensor_data_t *payload)
{
    if (!bq25798_is_initialised()) {
        return ESP_OK;
    }

    zero_charger(payload);

    int16_t ibat_ma = 0;
    uint16_t ibus_ma = 0;
    uint16_t vbus_mv = 0;
    uint16_t vbat_mv = 0;
    uint16_t vsys_mv = 0;
    bq25798_input_status_t input_status = {0};
    bool charging_enabled = false;

    esp_err_t err_ibat = bq25798_read_battery_current_ma(&ibat_ma);
    esp_err_t err_ibus = bq25798_read_input_current_ma(&ibus_ma);
    esp_err_t err_vbus = bq25798_read_vbus_voltage_mv(&vbus_mv);
    esp_err_t err_vbat = bq25798_read_vbat_voltage_mv(&vbat_mv);
    esp_err_t err_vsys = bq25798_read_vsys_voltage_mv(&vsys_mv);
    esp_err_t err_input = bq25798_get_input_status(&input_status);
    esp_err_t err_chg = bq25798_get_charging_enabled(&charging_enabled);

    if (err_ibat != ESP_OK) {
        ESP_LOGW(TAG, "BQ25798 ibat read failed: %s", esp_err_to_name(err_ibat));
    }
    if (err_ibus != ESP_OK) {
        ESP_LOGW(TAG, "BQ25798 ibus read failed: %s", esp_err_to_name(err_ibus));
    }
    if (err_vbus != ESP_OK) {
        ESP_LOGW(TAG, "BQ25798 vbus read failed: %s", esp_err_to_name(err_vbus));
    }
    if (err_vbat != ESP_OK) {
        ESP_LOGW(TAG, "BQ25798 vbat read failed: %s", esp_err_to_name(err_vbat));
    }
    if (err_vsys != ESP_OK) {
        ESP_LOGW(TAG, "BQ25798 vsys read failed: %s", esp_err_to_name(err_vsys));
    }
    if (err_input != ESP_OK) {
        ESP_LOGW(TAG, "BQ25798 input status failed: %s", esp_err_to_name(err_input));
    }
    if (err_chg != ESP_OK) {
        ESP_LOGW(TAG, "BQ25798 charging flag read failed: %s", esp_err_to_name(err_chg));
    }

    if ((err_ibat != ESP_OK) || (err_ibus != ESP_OK) ||
        (err_vbus != ESP_OK) || (err_vbat != ESP_OK) ||
        (err_vsys != ESP_OK) || (err_input != ESP_OK) ||
        (err_chg != ESP_OK)) {
        zero_charger(payload);
        return ESP_OK;
    }

    payload->charger.battery_current_ma = ibat_ma;
    payload->charger.input_current_ma = ibus_ma;
    payload->charger.vbus_mv = vbus_mv;
    payload->charger.vbat_mv = vbat_mv;
    payload->charger.vsys_mv = vsys_mv;
    payload->charger.status_flags = 0;
    payload->charger.reserved = 0;

    if (charging_enabled) {
        payload->charger.status_flags |= PACKETS_PAYLOAD_CHARGER_STATUS_CHARGING_ENABLED;
    }
    if (input_status.vbus_present) {
        payload->charger.status_flags |= PACKETS_PAYLOAD_CHARGER_STATUS_VBUS_PRESENT;
    }
    if (input_status.ac1_present) {
        payload->charger.status_flags |= PACKETS_PAYLOAD_CHARGER_STATUS_AC1_PRESENT;
    }
    if (input_status.ac2_present) {
        payload->charger.status_flags |= PACKETS_PAYLOAD_CHARGER_STATUS_AC2_PRESENT;
    }

    return ESP_OK;
}

static esp_err_t collect_gps(app_device_handles_t *handles, packets_payload_sensor_data_t *payload)
{
    if (handles->gps_uart == NULL) {
        return ESP_OK;
    }

    zero_gps(payload);

    gps_uart_fix_t fix = {0};
    esp_err_t err = gps_uart_get_last_fix(handles->gps_uart, &fix);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "GPS fix read failed: %s", esp_err_to_name(err));
        return ESP_OK;
    }

    payload->gps.last_update_ms = fix.last_update_ms;

    if (fix.has_fix) {
        payload->gps.fix_flags |= PACKETS_PAYLOAD_GPS_FLAG_FIX;
    }

    if (fix.has_position) {
        payload->gps.fix_flags |= PACKETS_PAYLOAD_GPS_FLAG_POSITION;
        double lat_scaled = fix.latitude_deg * 1e7;
        double lon_scaled = fix.longitude_deg * 1e7;
        long long lat_ll = llround(lat_scaled);
        long long lon_ll = llround(lon_scaled);
        payload->gps.latitude_e7 = clamp_ll_to_int32(lat_ll);
        payload->gps.longitude_e7 = clamp_ll_to_int32(lon_ll);
    }

    if (fix.has_altitude) {
        payload->gps.fix_flags |= PACKETS_PAYLOAD_GPS_FLAG_ALTITUDE;
        double alt_scaled = fix.altitude_m * 1000.0;
        long long alt_ll = llround(alt_scaled);
        payload->gps.altitude_mm = clamp_ll_to_int32(alt_ll);
    }

    if (fix.has_speed) {
        payload->gps.fix_flags |= PACKETS_PAYLOAD_GPS_FLAG_SPEED;
        double speed_scaled = fix.speed_knots * 100.0;
        if (speed_scaled < 0.0) {
            speed_scaled = 0.0;
        }
        if (speed_scaled > (double)UINT32_MAX) {
            speed_scaled = (double)UINT32_MAX;
        }
        payload->gps.speed_centi_knots = (uint32_t)llround(speed_scaled);
    }

    if (fix.has_course) {
        payload->gps.fix_flags |= PACKETS_PAYLOAD_GPS_FLAG_COURSE;
        double course_norm = fmod(fix.course_deg, 360.0);
        if (course_norm < 0.0) {
            course_norm += 360.0;
        }
        double course_scaled = course_norm * 100.0;
        long long course_ll = llround(course_scaled);
        if (course_ll >= 36000) {
            course_ll = 0;
        }
        if (course_ll < 0) {
            course_ll = 0;
        }
        payload->gps.course_centi_deg = (uint16_t)course_ll;
    }

    if (fix.has_timestamp) {
        payload->gps.fix_flags |= PACKETS_PAYLOAD_GPS_FLAG_TIMESTAMP;
        const int year = fix.timestamp.tm_year + 1900;
        const int month = fix.timestamp.tm_mon + 1;
        const int day = fix.timestamp.tm_mday;
        const int hour = fix.timestamp.tm_hour;
        const int minute = fix.timestamp.tm_min;
        const int second = fix.timestamp.tm_sec;

        if (year > 0 && year <= UINT16_MAX) {
            payload->gps.timestamp_year = (uint16_t)year;
        }
        if (month >= 1 && month <= 12) {
            payload->gps.timestamp_month = (uint8_t)month;
        }
        if (day >= 1 && day <= 31) {
            payload->gps.timestamp_day = (uint8_t)day;
        }
        if (hour >= 0 && hour <= 23) {
            payload->gps.timestamp_hour = (uint8_t)hour;
        }
        if (minute >= 0 && minute <= 59) {
            payload->gps.timestamp_minute = (uint8_t)minute;
        }
        if (second >= 0 && second <= 59) {
            payload->gps.timestamp_second = (uint8_t)second;
        }
    }

    if (fix.has_satellites && fix.satellites_used >= 0) {
        payload->gps.fix_flags |= PACKETS_PAYLOAD_GPS_FLAG_SATELLITES;
        if (fix.satellites_used > 255) {
            payload->gps.satellites_used = 255;
        } else {
            payload->gps.satellites_used = (uint8_t)fix.satellites_used;
        }
    }

    return ESP_OK;
}

esp_err_t packets_payload_sensor_data_collect(app_device_handles_t *handles,
                                              packets_payload_sensor_data_t *payload)
{
    if (handles == NULL || payload == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    packets_payload_sensor_data_init(payload);
    esp_err_t overall = ESP_OK;

    overall = record_first_error(overall, collect_rtc(handles, payload));
    overall = record_first_error(overall, collect_environment(handles, payload));
    overall = record_first_error(overall, collect_light(handles, payload));
    overall = record_first_error(overall, collect_adc(handles, payload));
    overall = record_first_error(overall, collect_charger(payload));
    overall = record_first_error(overall, collect_gps(handles, payload));

    if (bq25798_is_initialised()) {
        payload->has_charger_flags = true;
        payload->charger_flags.charger_flag0 = handles->last_bq25798_flags.charger_flag0;
        payload->charger_flags.charger_flag1 = handles->last_bq25798_flags.charger_flag1;
        payload->charger_flags.charger_flag2 = handles->last_bq25798_flags.charger_flag2;
        payload->charger_flags.charger_flag3 = handles->last_bq25798_flags.charger_flag3;
        payload->charger_flags.fault_flag0 = handles->last_bq25798_flags.fault_flag0;
        payload->charger_flags.fault_flag1 = handles->last_bq25798_flags.fault_flag1;
    }

    if (handles->mcp23017 != NULL) {
        payload->has_expander_snapshot = true;
        payload->expander_snapshot.flags = handles->last_mcp23017_int.flags;
        payload->expander_snapshot.captured = handles->last_mcp23017_int.captured;
    }

    return overall;
}

static esp_err_t append_field(uint8_t field_id,
                              const uint8_t *data,
                              size_t length,
                              uint8_t *buffer,
                              size_t buffer_size,
                              size_t *offset)
{
    if (*offset > buffer_size) {
        return ESP_ERR_NO_MEM;
    }
    size_t remaining = buffer_size - *offset;
    const size_t required = 1u + 2u + length;
    if (remaining < required) {
        return ESP_ERR_NO_MEM;
    }

    buffer[(*offset)++] = field_id;
    write_u16_le(&buffer[*offset], (uint16_t)length);
    *offset += 2;
    memcpy(&buffer[*offset], data, length);
    *offset += length;
    return ESP_OK;
}

esp_err_t packets_payload_sensor_data_serialize(const packets_payload_sensor_data_t *payload,
                                                uint8_t *buffer,
                                                size_t buffer_size,
                                                size_t *used_bytes)
{
    if (payload == NULL || buffer == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (payload->version != PACKETS_PAYLOAD_SENSOR_DATA_VERSION) {
        return ESP_ERR_INVALID_VERSION;
    }

    if (buffer_size == 0) {
        return ESP_ERR_INVALID_SIZE;
    }

    size_t offset = 0;
    buffer[offset++] = payload->version;

    uint8_t temp[PACKETS_FIELD_GPS_LENGTH] = {0};
    esp_err_t err = ESP_OK;

    if (payload->has_rtc) {
        temp[0] = (uint8_t)(payload->rtc.year & 0xFFu);
        temp[1] = (uint8_t)((payload->rtc.year >> 8) & 0xFFu);
        temp[2] = payload->rtc.month;
        temp[3] = payload->rtc.day;
        temp[4] = payload->rtc.hour;
        temp[5] = payload->rtc.minute;
        temp[6] = payload->rtc.second;
        temp[7] = payload->rtc.day_of_week;
        err = append_field(PACKETS_FIELD_RTC, temp, PACKETS_FIELD_RTC_LENGTH, buffer, buffer_size, &offset);
        if (err != ESP_OK) {
            return err;
        }
    }

    if (payload->has_environment) {
        temp[0] = payload->environment.data_flags;
        write_u16_le(&temp[1], (uint16_t)payload->environment.temperature_c_centi);
        write_u32_le(&temp[3], payload->environment.pressure_pa);
        write_u16_le(&temp[7], payload->environment.humidity_percent_centi);
        err = append_field(PACKETS_FIELD_ENVIRONMENT, temp, PACKETS_FIELD_ENVIRONMENT_LENGTH, buffer, buffer_size, &offset);
        if (err != ESP_OK) {
            return err;
        }
    }

    if (payload->has_light) {
        temp[0] = payload->light.data_flags;
        write_u16_le(&temp[1], payload->light.als_raw);
        write_u32_le(&temp[3], payload->light.lux_milli);
        err = append_field(PACKETS_FIELD_LIGHT, temp, PACKETS_FIELD_LIGHT_LENGTH, buffer, buffer_size, &offset);
        if (err != ESP_OK) {
            return err;
        }
    }

    if (payload->has_adc) {
        uint8_t count = payload->adc.channel_count;
        if (count > PACKETS_PAYLOAD_ADC_MAX_CHANNELS) {
            count = PACKETS_PAYLOAD_ADC_MAX_CHANNELS;
        }
        size_t length = 1u + (size_t)count * sizeof(int16_t);
        if (length > sizeof(temp)) {
            return ESP_ERR_NO_MEM;
        }
        temp[0] = count;
        for (uint8_t i = 0; i < count; ++i) {
            write_u16_le(&temp[1 + i * 2u], (uint16_t)payload->adc.channel_millivolts[i]);
        }
        err = append_field(PACKETS_FIELD_ADC, temp, length, buffer, buffer_size, &offset);
        if (err != ESP_OK) {
            return err;
        }
    }

    if (payload->has_charger) {
        write_u16_le(&temp[0], (uint16_t)payload->charger.battery_current_ma);
        write_u16_le(&temp[2], payload->charger.input_current_ma);
        write_u16_le(&temp[4], payload->charger.vbus_mv);
        write_u16_le(&temp[6], payload->charger.vbat_mv);
        write_u16_le(&temp[8], payload->charger.vsys_mv);
        temp[10] = payload->charger.status_flags;
        temp[11] = payload->charger.reserved;
        err = append_field(PACKETS_FIELD_CHARGER, temp, PACKETS_FIELD_CHARGER_LENGTH, buffer, buffer_size, &offset);
        if (err != ESP_OK) {
            return err;
        }
    }

    if (payload->has_gps) {
        temp[0] = payload->gps.fix_flags;
        write_u32_le(&temp[1], (uint32_t)payload->gps.latitude_e7);
        write_u32_le(&temp[5], (uint32_t)payload->gps.longitude_e7);
        write_u32_le(&temp[9], (uint32_t)payload->gps.altitude_mm);
        write_u32_le(&temp[13], payload->gps.speed_centi_knots);
        write_u16_le(&temp[17], payload->gps.course_centi_deg);
        write_u16_le(&temp[19], payload->gps.timestamp_year);
        temp[21] = payload->gps.timestamp_month;
        temp[22] = payload->gps.timestamp_day;
        temp[23] = payload->gps.timestamp_hour;
        temp[24] = payload->gps.timestamp_minute;
        temp[25] = payload->gps.timestamp_second;
        temp[26] = payload->gps.satellites_used;
        write_u64_le(&temp[27], payload->gps.last_update_ms);
        err = append_field(PACKETS_FIELD_GPS, temp, PACKETS_FIELD_GPS_LENGTH, buffer, buffer_size, &offset);
        if (err != ESP_OK) {
            return err;
        }
    }

    if (payload->has_charger_flags) {
        temp[0] = payload->charger_flags.charger_flag0;
        temp[1] = payload->charger_flags.charger_flag1;
        temp[2] = payload->charger_flags.charger_flag2;
        temp[3] = payload->charger_flags.charger_flag3;
        temp[4] = payload->charger_flags.fault_flag0;
        temp[5] = payload->charger_flags.fault_flag1;
        err = append_field(PACKETS_FIELD_CHARGER_FLAGS, temp, PACKETS_FIELD_CHARGER_FLAGS_LENGTH, buffer, buffer_size, &offset);
        if (err != ESP_OK) {
            return err;
        }
    }

    if (payload->has_expander_snapshot) {
        write_u16_le(&temp[0], payload->expander_snapshot.flags);
        write_u16_le(&temp[2], payload->expander_snapshot.captured);
        err = append_field(PACKETS_FIELD_EXPANDER_SNAPSHOT, temp, PACKETS_FIELD_EXPANDER_LENGTH, buffer, buffer_size, &offset);
        if (err != ESP_OK) {
            return err;
        }
    }

    if (used_bytes != NULL) {
        *used_bytes = offset;
    }

    return ESP_OK;
}

static void skip_unknown_field(size_t length, size_t *offset)
{
    *offset += length;
}

esp_err_t packets_payload_sensor_data_deserialize(packets_payload_sensor_data_t *payload,
                                                  const uint8_t *buffer,
                                                  size_t buffer_length)
{
    if (payload == NULL || buffer == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (buffer_length == 0) {
        return ESP_ERR_INVALID_SIZE;
    }

    packets_payload_sensor_data_init(payload);

    size_t offset = 0;
    payload->version = buffer[offset++];
    if (payload->version != PACKETS_PAYLOAD_SENSOR_DATA_VERSION) {
        return ESP_ERR_INVALID_VERSION;
    }

    while (offset + 3u <= buffer_length) {
        uint8_t field_id = buffer[offset++];
        uint16_t length = read_u16_le(&buffer[offset]);
        offset += 2;
        if (offset + length > buffer_length) {
            return ESP_ERR_INVALID_SIZE;
        }

        const uint8_t *data = &buffer[offset];

        switch (field_id) {
        case PACKETS_FIELD_RTC:
            if (length == PACKETS_FIELD_RTC_LENGTH) {
                payload->has_rtc = true;
                payload->rtc.year = (uint16_t)data[0] | (uint16_t)(data[1] << 8);
                payload->rtc.month = data[2];
                payload->rtc.day = data[3];
                payload->rtc.hour = data[4];
                payload->rtc.minute = data[5];
                payload->rtc.second = data[6];
                payload->rtc.day_of_week = data[7];
            }
            break;
        case PACKETS_FIELD_ENVIRONMENT:
            if (length == PACKETS_FIELD_ENVIRONMENT_LENGTH) {
                payload->has_environment = true;
                payload->environment.data_flags = data[0];
                payload->environment.temperature_c_centi = (int16_t)read_u16_le(&data[1]);
                payload->environment.pressure_pa = read_u32_le(&data[3]);
                payload->environment.humidity_percent_centi = read_u16_le(&data[7]);
            }
            break;
        case PACKETS_FIELD_LIGHT:
            if (length == PACKETS_FIELD_LIGHT_LENGTH) {
                payload->has_light = true;
                payload->light.data_flags = data[0];
                payload->light.als_raw = read_u16_le(&data[1]);
                payload->light.lux_milli = read_u32_le(&data[3]);
            }
            break;
        case PACKETS_FIELD_ADC:
            if (length >= 1u && length <= 1u + PACKETS_PAYLOAD_ADC_MAX_CHANNELS * sizeof(int16_t)) {
                payload->has_adc = true;
                uint8_t count = data[0];
                uint8_t max_count_from_length = (uint8_t)((length - 1u) / 2u);
                if (count > PACKETS_PAYLOAD_ADC_MAX_CHANNELS) {
                    count = PACKETS_PAYLOAD_ADC_MAX_CHANNELS;
                }
                if (count > max_count_from_length) {
                    count = max_count_from_length;
                }
                payload->adc.channel_count = count;
                for (uint8_t i = 0; i < count; ++i) {
                    payload->adc.channel_millivolts[i] = (int16_t)read_u16_le(&data[1 + i * 2u]);
                }
            }
            break;
        case PACKETS_FIELD_CHARGER:
            if (length == PACKETS_FIELD_CHARGER_LENGTH) {
                payload->has_charger = true;
                payload->charger.battery_current_ma = (int16_t)read_u16_le(&data[0]);
                payload->charger.input_current_ma = read_u16_le(&data[2]);
                payload->charger.vbus_mv = read_u16_le(&data[4]);
                payload->charger.vbat_mv = read_u16_le(&data[6]);
                payload->charger.vsys_mv = read_u16_le(&data[8]);
                payload->charger.status_flags = data[10];
                payload->charger.reserved = data[11];
            }
            break;
        case PACKETS_FIELD_GPS:
            if (length == PACKETS_FIELD_GPS_LENGTH) {
                payload->has_gps = true;
                payload->gps.fix_flags = data[0];
                payload->gps.latitude_e7 = (int32_t)read_u32_le(&data[1]);
                payload->gps.longitude_e7 = (int32_t)read_u32_le(&data[5]);
                payload->gps.altitude_mm = (int32_t)read_u32_le(&data[9]);
                payload->gps.speed_centi_knots = read_u32_le(&data[13]);
                payload->gps.course_centi_deg = read_u16_le(&data[17]);
                payload->gps.timestamp_year = read_u16_le(&data[19]);
                payload->gps.timestamp_month = data[21];
                payload->gps.timestamp_day = data[22];
                payload->gps.timestamp_hour = data[23];
                payload->gps.timestamp_minute = data[24];
                payload->gps.timestamp_second = data[25];
                payload->gps.satellites_used = data[26];
                payload->gps.last_update_ms = read_u64_le(&data[27]);
            }
            break;
        case PACKETS_FIELD_CHARGER_FLAGS:
            if (length == PACKETS_FIELD_CHARGER_FLAGS_LENGTH) {
                payload->has_charger_flags = true;
                payload->charger_flags.charger_flag0 = data[0];
                payload->charger_flags.charger_flag1 = data[1];
                payload->charger_flags.charger_flag2 = data[2];
                payload->charger_flags.charger_flag3 = data[3];
                payload->charger_flags.fault_flag0 = data[4];
                payload->charger_flags.fault_flag1 = data[5];
            }
            break;
        case PACKETS_FIELD_EXPANDER_SNAPSHOT:
            if (length == PACKETS_FIELD_EXPANDER_LENGTH) {
                payload->has_expander_snapshot = true;
                payload->expander_snapshot.flags = read_u16_le(&data[0]);
                payload->expander_snapshot.captured = read_u16_le(&data[2]);
            }
            break;
        default:
            skip_unknown_field(length, &offset);
            continue;
        }

        offset += length;
    }

    if (offset != buffer_length) {
        return ESP_ERR_INVALID_SIZE;
    }

    return ESP_OK;
}
