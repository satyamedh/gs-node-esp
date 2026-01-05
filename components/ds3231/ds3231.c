#include "ds3231.h"

#include <stdbool.h>
#include <stdlib.h>

#include "esp_check.h"
#include "esp_log.h"
#include "i2c_handler.h"

#define DS3231_REG_TIME_SECONDS   0x00
#define DS3231_REG_TIME_MINUTES   0x01
#define DS3231_REG_TIME_HOURS     0x02
#define DS3231_REG_TIME_DAY       0x03
#define DS3231_REG_TIME_DATE      0x04
#define DS3231_REG_TIME_MONTH     0x05
#define DS3231_REG_TIME_YEAR      0x06

#define DS3231_REG_ALARM1_SECONDS 0x07
#define DS3231_REG_ALARM1_MINUTES 0x08
#define DS3231_REG_ALARM1_HOURS   0x09
#define DS3231_REG_ALARM1_DAYDATE 0x0A

#define DS3231_REG_ALARM2_MINUTES 0x0B
#define DS3231_REG_ALARM2_HOURS   0x0C
#define DS3231_REG_ALARM2_DAYDATE 0x0D

#define DS3231_REG_CONTROL        0x0E
#define DS3231_REG_STATUS         0x0F

#define DS3231_CONTROL_EOSC       (1u << 7)
#define DS3231_CONTROL_A2IE       (1u << 1)
#define DS3231_CONTROL_A1IE       (1u << 0)

#define DS3231_STATUS_A2F         (1u << 1)
#define DS3231_STATUS_A1F         (1u << 0)

#define DS3231_ALARM_MASK_BIT     (1u << 7)
#define DS3231_ALARM_DYDT_BIT     (1u << 6)

static const char *TAG = "ds3231";

struct ds3231_context {
    ds3231_config_t cfg;
    bool channel_enabled;
};

static uint8_t ds3231_dec_to_bcd(uint8_t value)
{
    return (uint8_t)(((value / 10u) << 4) | (value % 10u));
}

static uint8_t ds3231_bcd_to_dec(uint8_t value)
{
    return (uint8_t)(((value >> 4) * 10u) + (value & 0x0Fu));
}

static esp_err_t ds3231_acquire_channel(ds3231_handle_t handle, bool *temp_enabled)
{
    if (temp_enabled != NULL) {
        *temp_enabled = false;
    }

    if (handle->cfg.mux == NULL) {
        return ESP_OK;
    }

    bool was_enabled = handle->channel_enabled;
    esp_err_t err = ds3231_connect(handle);
    if (err != ESP_OK) {
        return err;
    }

    if (!handle->cfg.keep_channel_enabled && !was_enabled && temp_enabled != NULL) {
        *temp_enabled = true;
    }

    return ESP_OK;
}

static esp_err_t ds3231_release_channel(ds3231_handle_t handle, bool temp_enabled)
{
    if (handle->cfg.mux == NULL) {
        return ESP_OK;
    }

    if (!handle->cfg.keep_channel_enabled && temp_enabled) {
        esp_err_t err = ds3231_disconnect(handle);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Failed to disable mux channel %u: %s", (unsigned)handle->cfg.mux_channel,
                     esp_err_to_name(err));
            return err;
        }
    }

    return ESP_OK;
}

static esp_err_t ds3231_write_registers(ds3231_handle_t handle, uint8_t start_reg,
                                        const uint8_t *data, size_t length)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(data != NULL || length == 0, ESP_ERR_INVALID_ARG, TAG, "data pointer is NULL");

    if (length == 0) {
        return ESP_OK;
    }

    bool temp_enabled = false;
    esp_err_t err = ds3231_acquire_channel(handle, &temp_enabled);
    if (err != ESP_OK) {
        return err;
    }

    err = i2c_handler_acquire_bus(0);
    if (err != ESP_OK) {
        ds3231_release_channel(handle, temp_enabled);
        return err;
    }

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (cmd == NULL) {
        i2c_handler_release_bus();
        ds3231_release_channel(handle, temp_enabled);
        return ESP_ERR_NO_MEM;
    }

    err = i2c_master_start(cmd);
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, (handle->cfg.i2c_address << 1) | I2C_MASTER_WRITE, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, start_reg, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_write(cmd, data, length, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_stop(cmd);
    }

    if (err == ESP_OK) {
        err = i2c_handler_cmd_begin(cmd, 0);
    }

    i2c_cmd_link_delete(cmd);
    i2c_handler_release_bus();

    esp_err_t release_err = ds3231_release_channel(handle, temp_enabled);
    if (err == ESP_OK && release_err != ESP_OK) {
        return release_err;
    }

    return err;
}

static esp_err_t ds3231_read_registers(ds3231_handle_t handle, uint8_t start_reg,
                                       uint8_t *data, size_t length)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(data != NULL || length == 0, ESP_ERR_INVALID_ARG, TAG, "data pointer is NULL");

    if (length == 0) {
        return ESP_OK;
    }

    bool temp_enabled = false;
    esp_err_t err = ds3231_acquire_channel(handle, &temp_enabled);
    if (err != ESP_OK) {
        return err;
    }

    err = i2c_handler_acquire_bus(0);
    if (err != ESP_OK) {
        ds3231_release_channel(handle, temp_enabled);
        return err;
    }

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (cmd == NULL) {
        i2c_handler_release_bus();
        ds3231_release_channel(handle, temp_enabled);
        return ESP_ERR_NO_MEM;
    }

    err = i2c_master_start(cmd);
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, (handle->cfg.i2c_address << 1) | I2C_MASTER_WRITE, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, start_reg, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_start(cmd);
    }
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, (handle->cfg.i2c_address << 1) | I2C_MASTER_READ, true);
    }
    if (err == ESP_OK) {
        if (length > 1) {
            err = i2c_master_read(cmd, data, length - 1, I2C_MASTER_ACK);
        }
    }
    if (err == ESP_OK) {
        err = i2c_master_read_byte(cmd, &data[length - 1], I2C_MASTER_NACK);
    }
    if (err == ESP_OK) {
        err = i2c_master_stop(cmd);
    }

    if (err == ESP_OK) {
        err = i2c_handler_cmd_begin(cmd, 0);
    }

    i2c_cmd_link_delete(cmd);
    i2c_handler_release_bus();

    esp_err_t release_err = ds3231_release_channel(handle, temp_enabled);
    if (err == ESP_OK && release_err != ESP_OK) {
        return release_err;
    }

    return err;
}

void ds3231_get_default_config(ds3231_config_t *config)
{
    if (config == NULL) {
        return;
    }

    config->i2c_address = DS3231_I2C_ADDRESS;
    config->mux = NULL;
    config->mux_channel = TCA9548A_CHANNEL_0;
    config->keep_channel_enabled = true;
}

esp_err_t ds3231_init(const ds3231_config_t *config, ds3231_handle_t *handle)
{
    ESP_RETURN_ON_FALSE(config != NULL, ESP_ERR_INVALID_ARG, TAG, "config pointer is NULL");
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    if (i2c_handler_get_port() == I2C_NUM_MAX) {
        ESP_LOGE(TAG, "I2C handler not initialised");
        return ESP_ERR_INVALID_STATE;
    }

    ds3231_handle_t ctx = calloc(1, sizeof(*ctx));
    if (ctx == NULL) {
        return ESP_ERR_NO_MEM;
    }

    ctx->cfg = *config;
    if (ctx->cfg.i2c_address == 0) {
        ctx->cfg.i2c_address = DS3231_I2C_ADDRESS;
    }
    ctx->channel_enabled = false;

    esp_err_t mux_err = ds3231_connect(ctx);
    if (mux_err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable mux channel %u: %s", (unsigned)ctx->cfg.mux_channel,
                 esp_err_to_name(mux_err));
        free(ctx);
        return mux_err;
    }

    uint8_t control = 0;
    esp_err_t err = ds3231_read_registers(ctx, DS3231_REG_CONTROL, &control, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read control register: %s", esp_err_to_name(err));
        if (ctx->cfg.mux != NULL) {
            ds3231_disconnect(ctx);
        }
        free(ctx);
        return err;
    }

    control &= (uint8_t)~DS3231_CONTROL_EOSC;
    err = ds3231_write_registers(ctx, DS3231_REG_CONTROL, &control, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start oscillator: %s", esp_err_to_name(err));
        if (ctx->cfg.mux != NULL) {
            ds3231_disconnect(ctx);
        }
        free(ctx);
        return err;
    }

    if (!ctx->cfg.keep_channel_enabled && ctx->cfg.mux != NULL) {
        mux_err = ds3231_disconnect(ctx);
        if (mux_err != ESP_OK) {
            ESP_LOGW(TAG, "Failed to disable mux channel after init: %s", esp_err_to_name(mux_err));
        }
    }

    *handle = ctx;
    ESP_LOGI(TAG, "DS3231 initialised at address 0x%02X", ctx->cfg.i2c_address);

    return ESP_OK;
}

esp_err_t ds3231_deinit(ds3231_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    if (handle->cfg.mux != NULL) {
        esp_err_t err = ds3231_disconnect(handle);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Failed to disconnect DS3231 during deinit: %s", esp_err_to_name(err));
        }
    }

    free(handle);
    return ESP_OK;
}

esp_err_t ds3231_connect(ds3231_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    if (handle->cfg.mux == NULL) {
        return ESP_OK;
    }

    if (handle->channel_enabled) {
        return ESP_OK;
    }

    esp_err_t err = tca9548a_enable_channel(handle->cfg.mux, handle->cfg.mux_channel);
    if (err == ESP_OK) {
        handle->channel_enabled = true;
        ESP_LOGD(TAG, "Mux channel %u enabled for DS3231", (unsigned)handle->cfg.mux_channel);
    }

    return err;
}

esp_err_t ds3231_disconnect(ds3231_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    if (handle->cfg.mux == NULL) {
        return ESP_OK;
    }

    if (!handle->channel_enabled) {
        return ESP_OK;
    }

    esp_err_t err = tca9548a_disable_channel(handle->cfg.mux, handle->cfg.mux_channel);
    if (err == ESP_OK) {
        handle->channel_enabled = false;
        ESP_LOGD(TAG, "Mux channel %u disabled for DS3231", (unsigned)handle->cfg.mux_channel);
    }

    return err;
}

static bool ds3231_datetime_valid(const ds3231_datetime_t *dt)
{
    if (dt == NULL) {
        return false;
    }

    if (dt->seconds > 59u || dt->minutes > 59u || dt->month == 0u || dt->month > 12u || dt->day == 0u || dt->day > 31u || dt->day_of_week == 0u || dt->day_of_week > 7u || dt->year > 99u) {
        return false;
    }

    if (dt->use_12h_format) {
        return (dt->hours >= 1u && dt->hours <= 12u);
    }

    return dt->hours <= 23u;
}

esp_err_t ds3231_set_datetime(ds3231_handle_t handle, const ds3231_datetime_t *datetime)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(ds3231_datetime_valid(datetime), ESP_ERR_INVALID_ARG, TAG, "datetime invalid");

    uint8_t buffer[7];

    buffer[0] = ds3231_dec_to_bcd(datetime->seconds) & 0x7Fu;
    buffer[1] = ds3231_dec_to_bcd(datetime->minutes) & 0x7Fu;

    if (datetime->use_12h_format) {
        uint8_t hour = datetime->hours;
        if (hour == 0u) {
            hour = 12u;
        }
        if (hour > 12u) {
            hour = (uint8_t)((hour - 1u) % 12u + 1u);
        }
        uint8_t hour_reg = ds3231_dec_to_bcd(hour) & 0x1Fu;
        hour_reg |= (1u << 6);
        if (datetime->is_pm) {
            hour_reg |= (1u << 5);
        }
        buffer[2] = hour_reg;
    } else {
        buffer[2] = ds3231_dec_to_bcd(datetime->hours % 24u) & 0x3Fu;
    }

    buffer[3] = ds3231_dec_to_bcd(datetime->day_of_week) & 0x07u;
    buffer[4] = ds3231_dec_to_bcd(datetime->day) & 0x3Fu;

    uint8_t month_reg = ds3231_dec_to_bcd(datetime->month) & 0x7Fu;
    if (datetime->century) {
        month_reg |= 0x80u;
    }
    buffer[5] = month_reg;

    buffer[6] = ds3231_dec_to_bcd(datetime->year);

    return ds3231_write_registers(handle, DS3231_REG_TIME_SECONDS, buffer, sizeof(buffer));
}

esp_err_t ds3231_get_datetime(ds3231_handle_t handle, ds3231_datetime_t *datetime)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(datetime != NULL, ESP_ERR_INVALID_ARG, TAG, "datetime pointer is NULL");

    uint8_t buffer[7] = {0};
    esp_err_t err = ds3231_read_registers(handle, DS3231_REG_TIME_SECONDS, buffer, sizeof(buffer));
    if (err != ESP_OK) {
        return err;
    }

    datetime->seconds = ds3231_bcd_to_dec((uint8_t)(buffer[0] & 0x7Fu));
    datetime->minutes = ds3231_bcd_to_dec((uint8_t)(buffer[1] & 0x7Fu));

    if ((buffer[2] & (1u << 6)) != 0u) {
        datetime->use_12h_format = true;
        datetime->is_pm = (buffer[2] & (1u << 5)) != 0u;
        datetime->hours = ds3231_bcd_to_dec((uint8_t)(buffer[2] & 0x1Fu));
        if (datetime->hours == 0u) {
            datetime->hours = 12u;
        }
    } else {
        datetime->use_12h_format = false;
        datetime->is_pm = false;
        datetime->hours = ds3231_bcd_to_dec((uint8_t)(buffer[2] & 0x3Fu));
    }

    datetime->day_of_week = ds3231_bcd_to_dec((uint8_t)(buffer[3] & 0x07u));
    datetime->day = ds3231_bcd_to_dec((uint8_t)(buffer[4] & 0x3Fu));

    datetime->century = (buffer[5] & 0x80u) != 0u;
    datetime->month = ds3231_bcd_to_dec((uint8_t)(buffer[5] & 0x7Fu));
    datetime->year = ds3231_bcd_to_dec(buffer[6]);

    return ESP_OK;
}

static esp_err_t ds3231_validate_alarm_day(bool use_day_of_week, uint8_t day)
{
    if (use_day_of_week) {
        return (day >= 1u && day <= 7u) ? ESP_OK : ESP_ERR_INVALID_ARG;
    }

    return (day >= 1u && day <= 31u) ? ESP_OK : ESP_ERR_INVALID_ARG;
}

static uint8_t ds3231_encode_hours(uint8_t hours, bool use_12h_format, bool is_pm)
{
    if (use_12h_format) {
        uint8_t value = hours;
        if (value == 0u) {
            value = 12u;
        }
        if (value > 12u) {
            value = (uint8_t)((value - 1u) % 12u + 1u);
        }
        uint8_t encoded = ds3231_dec_to_bcd(value) & 0x1Fu;
        encoded |= (1u << 6);
        if (is_pm) {
            encoded |= (1u << 5);
        }
        return encoded;
    }

    return ds3231_dec_to_bcd(hours % 24u) & 0x3Fu;
}

esp_err_t ds3231_configure_alarm1(ds3231_handle_t handle, const ds3231_alarm1_config_t *alarm)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(alarm != NULL, ESP_ERR_INVALID_ARG, TAG, "alarm pointer is NULL");

    if (alarm->match_seconds && alarm->seconds > 59u) {
        return ESP_ERR_INVALID_ARG;
    }
    if (alarm->match_minutes && alarm->minutes > 59u) {
        return ESP_ERR_INVALID_ARG;
    }
    if (alarm->match_hours) {
        if (alarm->use_12h_format) {
            if (alarm->hours < 1u || alarm->hours > 12u) {
                return ESP_ERR_INVALID_ARG;
            }
        } else if (alarm->hours > 23u) {
            return ESP_ERR_INVALID_ARG;
        }
    }
    if (alarm->match_day) {
        if (ds3231_validate_alarm_day(alarm->use_day_of_week, alarm->day) != ESP_OK) {
            return ESP_ERR_INVALID_ARG;
        }
    }

    uint8_t registers[4];

    registers[0] = ds3231_dec_to_bcd(alarm->seconds % 60u) & 0x7Fu;
    if (!alarm->match_seconds) {
        registers[0] |= DS3231_ALARM_MASK_BIT;
    }

    registers[1] = ds3231_dec_to_bcd(alarm->minutes % 60u) & 0x7Fu;
    if (!alarm->match_minutes) {
        registers[1] |= DS3231_ALARM_MASK_BIT;
    }

    registers[2] = ds3231_encode_hours(alarm->hours, alarm->use_12h_format, alarm->is_pm);
    if (!alarm->match_hours) {
        registers[2] |= DS3231_ALARM_MASK_BIT;
    }

    uint8_t day_value = alarm->use_day_of_week ? (alarm->day % 8u) : alarm->day;
    day_value = ds3231_dec_to_bcd(day_value) & 0x3Fu;
    if (alarm->use_day_of_week) {
        day_value |= DS3231_ALARM_DYDT_BIT;
    }
    if (!alarm->match_day) {
        day_value |= DS3231_ALARM_MASK_BIT;
    }
    registers[3] = day_value;

    return ds3231_write_registers(handle, DS3231_REG_ALARM1_SECONDS, registers, sizeof(registers));
}

esp_err_t ds3231_configure_alarm2(ds3231_handle_t handle, const ds3231_alarm2_config_t *alarm)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");
    ESP_RETURN_ON_FALSE(alarm != NULL, ESP_ERR_INVALID_ARG, TAG, "alarm pointer is NULL");

    if (alarm->match_minutes && alarm->minutes > 59u) {
        return ESP_ERR_INVALID_ARG;
    }
    if (alarm->match_hours) {
        if (alarm->use_12h_format) {
            if (alarm->hours < 1u || alarm->hours > 12u) {
                return ESP_ERR_INVALID_ARG;
            }
        } else if (alarm->hours > 23u) {
            return ESP_ERR_INVALID_ARG;
        }
    }
    if (alarm->match_day) {
        if (ds3231_validate_alarm_day(alarm->use_day_of_week, alarm->day) != ESP_OK) {
            return ESP_ERR_INVALID_ARG;
        }
    }

    uint8_t registers[3];

    registers[0] = ds3231_dec_to_bcd(alarm->minutes % 60u) & 0x7Fu;
    if (!alarm->match_minutes) {
        registers[0] |= DS3231_ALARM_MASK_BIT;
    }

    registers[1] = ds3231_encode_hours(alarm->hours, alarm->use_12h_format, alarm->is_pm);
    if (!alarm->match_hours) {
        registers[1] |= DS3231_ALARM_MASK_BIT;
    }

    uint8_t day_value = alarm->use_day_of_week ? (alarm->day % 8u) : alarm->day;
    day_value = ds3231_dec_to_bcd(day_value) & 0x3Fu;
    if (alarm->use_day_of_week) {
        day_value |= DS3231_ALARM_DYDT_BIT;
    }
    if (!alarm->match_day) {
        day_value |= DS3231_ALARM_MASK_BIT;
    }
    registers[2] = day_value;

    return ds3231_write_registers(handle, DS3231_REG_ALARM2_MINUTES, registers, sizeof(registers));
}

esp_err_t ds3231_get_alarm_flags(ds3231_handle_t handle, bool *alarm1_triggered, bool *alarm2_triggered)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    uint8_t status = 0;
    esp_err_t err = ds3231_read_registers(handle, DS3231_REG_STATUS, &status, 1);
    if (err != ESP_OK) {
        return err;
    }

    if (alarm1_triggered != NULL) {
        *alarm1_triggered = (status & DS3231_STATUS_A1F) != 0u;
    }
    if (alarm2_triggered != NULL) {
        *alarm2_triggered = (status & DS3231_STATUS_A2F) != 0u;
    }

    return ESP_OK;
}

esp_err_t ds3231_clear_alarm_flags(ds3231_handle_t handle, bool clear_alarm1, bool clear_alarm2)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, TAG, "handle pointer is NULL");

    if (!clear_alarm1 && !clear_alarm2) {
        return ESP_OK;
    }

    uint8_t status = 0;
    esp_err_t err = ds3231_read_registers(handle, DS3231_REG_STATUS, &status, 1);
    if (err != ESP_OK) {
        return err;
    }

    if (clear_alarm1) {
        status &= (uint8_t)~DS3231_STATUS_A1F;
    }
    if (clear_alarm2) {
        status &= (uint8_t)~DS3231_STATUS_A2F;
    }

    return ds3231_write_registers(handle, DS3231_REG_STATUS, &status, 1);
}
