#include "gps_uart.h"

#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nmea/gpgga.h"
#include "nmea/gprmc.h"
#include "nmea/nmea.h"
#include "nmea/parser.h"

#define GPS_UART_POWER_MASK MCP23017_PIN_GPB(4)

#define GPS_UART_DEFAULT_STACK_SIZE 4096U
#define GPS_UART_DEFAULT_BUFFER_SIZE 1024U
#define GPS_UART_DRIVER_BUFFER_SIZE 4096U
#define GPS_UART_DEFAULT_TIMEOUT_MS 200U
#define GPS_UART_MAX_SENTENCE_LEN (NMEA_MAX_LENGTH + 4U)

struct gps_uart_context {
    gps_uart_config_t cfg;
    TaskHandle_t task_handle;
    SemaphoreHandle_t done_sem;
    SemaphoreHandle_t fix_mutex;
    volatile bool stop_requested;
    app_device_handles_t *handles;
    mcp23017_handle_t mcp_handle;
    gps_uart_fix_t last_fix;
    bool fix_populated;
    struct tm last_zda_time;
    bool zda_populated;
    uint64_t last_zda_update_ms;
    char sentence_buf[GPS_UART_MAX_SENTENCE_LEN];
    size_t sentence_len;
};

static const char *TAG = "gps_uart";
static gps_uart_handle_t s_active_ctx;
static bool s_nmea_loaded;

static void gps_uart_ensure_nmea_loaded(void);
static esp_err_t gps_uart_set_power_gpio(gps_uart_handle_t ctx, bool enable, bool *changed);
static void gps_uart_attach_handles(gps_uart_handle_t ctx, app_device_handles_t *handles);
static void gps_uart_detach_handles(gps_uart_handle_t ctx);
static void gps_uart_reader_task(void *arg);
static void gps_uart_process_stream(gps_uart_handle_t ctx, const uint8_t *data, size_t len);
static void gps_uart_parse_sentence(gps_uart_handle_t ctx, char *sentence, size_t length);
static void gps_uart_update_from_rmc(gps_uart_handle_t ctx, const nmea_gprmc_s *rmc);
static void gps_uart_update_from_gga(gps_uart_handle_t ctx, const nmea_gpgga_s *gga);
static void gps_uart_update_from_zda(gps_uart_handle_t ctx, const struct tm *time_snapshot);
static bool gps_uart_parse_zda_sentence(const char *sentence, struct tm *out_tm);
static double gps_uart_position_to_decimal(const nmea_position *pos);

static void gps_uart_ensure_nmea_loaded(void)
{
    if (s_nmea_loaded) {
        return;
    }

    int loaded = nmea_load_parsers();
    if (loaded <= 0) {
        ESP_LOGW(TAG, "nmea_load_parsers returned %d", loaded);
    } else {
        ESP_LOGI(TAG, "nmea_load_parsers initialised %d parsers", loaded);
    }
    s_nmea_loaded = true;
}

static esp_err_t gps_uart_set_power_gpio(gps_uart_handle_t ctx, bool enable, bool *changed)
{
    if (ctx->mcp_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    const uint16_t mask = GPS_UART_POWER_MASK;
    const uint16_t value = enable ? 0 : mask;

    return mcp23017_write_gpio_mask(ctx->mcp_handle, mask, value, changed);
}

static void gps_uart_attach_handles(gps_uart_handle_t ctx, app_device_handles_t *handles)
{
    ctx->handles = handles;
    ctx->mcp_handle = NULL;

    if (handles != NULL) {
        ctx->mcp_handle = handles->mcp23017;
        handles->gps_uart = ctx;
    }
}

static void gps_uart_detach_handles(gps_uart_handle_t ctx)
{
    if (ctx->handles != NULL && ctx->handles->gps_uart == ctx) {
        ctx->handles->gps_uart = NULL;
    }

    ctx->handles = NULL;
    ctx->mcp_handle = NULL;
}

static void gps_uart_reader_task(void *arg)
{
    gps_uart_handle_t ctx = (gps_uart_handle_t)arg;
    uint8_t *buffer = malloc(ctx->cfg.task_buffer_size);

    if (buffer == NULL) {
        ESP_LOGE(TAG, "Failed to allocate %zu bytes for GPS buffer", ctx->cfg.task_buffer_size);
        goto task_exit;
    }

    while (!ctx->stop_requested) {
        const TickType_t timeout_ticks = pdMS_TO_TICKS(ctx->cfg.read_timeout_ms);
        const int len = uart_read_bytes(ctx->cfg.port, buffer, ctx->cfg.task_buffer_size, timeout_ticks);

        if (len < 0) {
            ESP_LOGE(TAG, "uart_read_bytes returned error %d", len);
            break;
        }

        if (len > 0) {
            gps_uart_process_stream(ctx, buffer, (size_t)len);
        }
    }

    free(buffer);

    ESP_LOGI(TAG, "GPS UART reader task exiting");

task_exit:
    ctx->task_handle = NULL;
    if (ctx->done_sem != NULL) {
        xSemaphoreGive(ctx->done_sem);
    }
    vTaskDelete(NULL);
}

static void gps_uart_process_stream(gps_uart_handle_t ctx, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; ++i) {
        const char ch = (char)data[i];

        if (ch == '$') {
            ctx->sentence_buf[0] = ch;
            ctx->sentence_len = 1U;
            continue;
        }

        if (ctx->sentence_len == 0U) {
            continue;
        }

        if (ctx->sentence_len >= GPS_UART_MAX_SENTENCE_LEN - 1U) {
            ESP_LOGW(TAG, "Dropping overlong NMEA sentence");
            ctx->sentence_len = 0U;
            continue;
        }

        ctx->sentence_buf[ctx->sentence_len++] = ch;

        if (ch == '\n') {
            ctx->sentence_buf[ctx->sentence_len] = '\0';
            gps_uart_parse_sentence(ctx, ctx->sentence_buf, ctx->sentence_len);
            ctx->sentence_len = 0U;
        }
    }
}

static void gps_uart_parse_sentence(gps_uart_handle_t ctx, char *sentence, size_t length)
{
    if (length < 9U) {
        return;
    }

    if (nmea_validate(sentence, length, 1) != 0) {
        ESP_LOGD(TAG, "Invalid NMEA sentence: %.*s", (int)length, sentence);
        return;
    }

    if (length >= 7U) {
        const char *payload = sentence + 1;
        if ((strncmp(payload, "GNZDA", 5) == 0) || (strncmp(payload, "GPZDA", 5) == 0)) {
            struct tm zda_time = { 0 };
            if (gps_uart_parse_zda_sentence(sentence, &zda_time)) {
                gps_uart_update_from_zda(ctx, &zda_time);
            }
            return;
        }
    }

    nmea_s *parsed = nmea_parse(sentence, length, 1);
    if (parsed == NULL) {
        ESP_LOGD(TAG, "nmea_parse failed for %.*s", (int)length, sentence);
        return;
    }

    switch (parsed->type) {
    case NMEA_GPRMC:
        gps_uart_update_from_rmc(ctx, (const nmea_gprmc_s *)parsed);
        break;
    case NMEA_GPGGA:
        gps_uart_update_from_gga(ctx, (const nmea_gpgga_s *)parsed);
        break;
    default:
        break;
    }

    nmea_free(parsed);
}

static double gps_uart_position_to_decimal(const nmea_position *pos)
{
    const double deg = (double)pos->degrees;
    const double minutes = pos->minutes / 60.0;
    double value = deg + minutes;

    if (pos->cardinal == NMEA_CARDINAL_DIR_SOUTH || pos->cardinal == NMEA_CARDINAL_DIR_WEST) {
        value = -value;
    }

    return value;
}

static void gps_uart_update_from_rmc(gps_uart_handle_t ctx, const nmea_gprmc_s *rmc)
{
    if (ctx->fix_mutex == NULL) {
        return;
    }

    if (xSemaphoreTake(ctx->fix_mutex, portMAX_DELAY) != pdTRUE) {
        return;
    }

    gps_uart_fix_t *fix = &ctx->last_fix;
    const uint64_t now_ms = (uint64_t)(esp_timer_get_time() / 1000ULL);

    fix->last_update_ms = now_ms;
    fix->has_timestamp = true;
    fix->timestamp = rmc->date_time;

    if (rmc->valid) {
        fix->has_fix = true;
        fix->has_position = true;
        fix->latitude_deg = gps_uart_position_to_decimal(&rmc->latitude);
        fix->longitude_deg = gps_uart_position_to_decimal(&rmc->longitude);
        fix->has_speed = true;
        fix->speed_knots = rmc->gndspd_knots;
        fix->has_course = true;
        fix->course_deg = rmc->track_deg;
    } else {
        fix->has_fix = false;
        fix->has_position = false;
        fix->has_speed = false;
        fix->has_course = false;
    }

    ctx->fix_populated = true;

    xSemaphoreGive(ctx->fix_mutex);

    ESP_LOGD(TAG, "GPRMC fix valid=%d lat=%.6f lon=%.6f speed=%.2f", rmc->valid ? 1 : 0,
             fix->latitude_deg, fix->longitude_deg, fix->speed_knots);
}

static void gps_uart_update_from_gga(gps_uart_handle_t ctx, const nmea_gpgga_s *gga)
{
    if (ctx->fix_mutex == NULL) {
        return;
    }

    if (xSemaphoreTake(ctx->fix_mutex, portMAX_DELAY) != pdTRUE) {
        return;
    }

    gps_uart_fix_t *fix = &ctx->last_fix;
    const uint64_t now_ms = (uint64_t)(esp_timer_get_time() / 1000ULL);
    const bool fix_ok = gga->position_fix > 0;

    fix->last_update_ms = now_ms;
    fix->has_satellites = true;
    fix->satellites_used = gga->n_satellites;

    if (fix_ok) {
        fix->has_fix = true;
        fix->has_position = true;
        fix->latitude_deg = gps_uart_position_to_decimal(&gga->latitude);
        fix->longitude_deg = gps_uart_position_to_decimal(&gga->longitude);
    } else {
        fix->has_fix = false;
    }

    if (fix_ok && gga->altitude_unit == 'M') {
        fix->has_altitude = true;
        fix->altitude_m = gga->altitude;
    } else {
        fix->has_altitude = false;
    }

    ctx->fix_populated = true;

    xSemaphoreGive(ctx->fix_mutex);

    ESP_LOGD(TAG, "GPGGA fix mode=%u sats=%d alt=%.1f",
             (unsigned)gga->position_fix, gga->n_satellites, gga->altitude);
}

static bool gps_uart_parse_zda_sentence(const char *sentence, struct tm *out_tm)
{
    if (sentence == NULL || out_tm == NULL) {
        return false;
    }

    size_t length = strnlen(sentence, GPS_UART_MAX_SENTENCE_LEN);
    if (length == 0U || length >= GPS_UART_MAX_SENTENCE_LEN) {
        return false;
    }

    char buffer[GPS_UART_MAX_SENTENCE_LEN];
    memcpy(buffer, sentence, length + 1U);

    char *saveptr = NULL;
    (void)strtok_r(buffer, ",", &saveptr); /* Skip talker */

    char *time_field = strtok_r(NULL, ",", &saveptr);
    char *day_field = strtok_r(NULL, ",", &saveptr);
    char *month_field = strtok_r(NULL, ",", &saveptr);
    char *year_field = strtok_r(NULL, ",", &saveptr);

    if (time_field == NULL || day_field == NULL || month_field == NULL || year_field == NULL) {
        return false;
    }

    if (strlen(time_field) < 6U) {
        return false;
    }

    for (size_t i = 0; i < 6U; ++i) {
        if (!isdigit((unsigned char)time_field[i])) {
            return false;
        }
    }

    int hour = (time_field[0] - '0') * 10 + (time_field[1] - '0');
    int minute = (time_field[2] - '0') * 10 + (time_field[3] - '0');
    int second = (time_field[4] - '0') * 10 + (time_field[5] - '0');

    char *endptr = NULL;
    long day = strtol(day_field, &endptr, 10);
    if (endptr == day_field) {
        return false;
    }

    endptr = NULL;
    long month = strtol(month_field, &endptr, 10);
    if (endptr == month_field) {
        return false;
    }

    endptr = NULL;
    long year = strtol(year_field, &endptr, 10);
    if (endptr == year_field) {
        return false;
    }

    if (hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 59) {
        return false;
    }

    if (day < 1 || day > 31 || month < 1 || month > 12 || year < 1900) {
        return false;
    }

    struct tm tm_snapshot = { 0 };
    tm_snapshot.tm_hour = hour;
    tm_snapshot.tm_min = minute;
    tm_snapshot.tm_sec = second;
    tm_snapshot.tm_mday = (int)day;
    tm_snapshot.tm_mon = (int)month - 1;
    tm_snapshot.tm_year = (int)year - 1900;
    tm_snapshot.tm_isdst = 0;

    *out_tm = tm_snapshot;
    return true;
}

static void gps_uart_update_from_zda(gps_uart_handle_t ctx, const struct tm *time_snapshot)
{
    if (ctx->fix_mutex == NULL || time_snapshot == NULL) {
        return;
    }

    if (xSemaphoreTake(ctx->fix_mutex, portMAX_DELAY) != pdTRUE) {
        return;
    }

    ctx->last_zda_time = *time_snapshot;
    ctx->zda_populated = true;
    ctx->last_zda_update_ms = (uint64_t)(esp_timer_get_time() / 1000ULL);

    xSemaphoreGive(ctx->fix_mutex);

    ESP_LOGD(TAG, "GNZDA timestamp %04d-%02d-%02d %02d:%02d:%02d",
             time_snapshot->tm_year + 1900,
             time_snapshot->tm_mon + 1,
             time_snapshot->tm_mday,
             time_snapshot->tm_hour,
             time_snapshot->tm_min,
             time_snapshot->tm_sec);
}

void gps_uart_get_default_config(gps_uart_config_t *config)
{
    if (config == NULL) {
        return;
    }

    config->port = UART_NUM_1;
    config->tx_io_num = GPIO_NUM_14;
    config->rx_io_num = GPIO_NUM_3;
    config->baud_rate = 9600;
    config->driver_buffer_size = GPS_UART_DRIVER_BUFFER_SIZE;
    config->task_buffer_size = GPS_UART_DEFAULT_BUFFER_SIZE;
    config->task_stack_size = GPS_UART_DEFAULT_STACK_SIZE;
    config->task_priority = tskIDLE_PRIORITY + 4;
    config->read_timeout_ms = GPS_UART_DEFAULT_TIMEOUT_MS;
}

static esp_err_t gps_uart_validate_config(const gps_uart_config_t *config)
{
    if (config == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (config->task_stack_size < configMINIMAL_STACK_SIZE) {
        return ESP_ERR_INVALID_ARG;
    }

    if (config->driver_buffer_size == 0 || config->task_buffer_size == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    if (config->baud_rate <= 0) {
        return ESP_ERR_INVALID_ARG;
    }

    return ESP_OK;
}

esp_err_t gps_uart_start(const gps_uart_config_t *config,
                         app_device_handles_t *handles,
                         gps_uart_handle_t *handle)
{
    esp_err_t err = gps_uart_validate_config(config);
    if (err != ESP_OK) {
        return err;
    }

    if (s_active_ctx != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    gps_uart_handle_t ctx = calloc(1, sizeof(*ctx));
    if (ctx == NULL) {
        return ESP_ERR_NO_MEM;
    }

    ctx->cfg = *config;
    ctx->done_sem = xSemaphoreCreateBinary();
    if (ctx->done_sem == NULL) {
        free(ctx);
        return ESP_ERR_NO_MEM;
    }
    (void)xSemaphoreTake(ctx->done_sem, 0);

    ctx->fix_mutex = xSemaphoreCreateMutex();
    if (ctx->fix_mutex == NULL) {
        vSemaphoreDelete(ctx->done_sem);
        free(ctx);
        return ESP_ERR_NO_MEM;
    }

    gps_uart_ensure_nmea_loaded();

    gps_uart_attach_handles(ctx, handles);

    const uart_config_t uart_cfg = {
        .baud_rate = ctx->cfg.baud_rate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .source_clk = UART_SCLK_DEFAULT,
    };

    err = uart_driver_install(ctx->cfg.port, ctx->cfg.driver_buffer_size, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install failed: %s", esp_err_to_name(err));
        vSemaphoreDelete(ctx->done_sem);
        vSemaphoreDelete(ctx->fix_mutex);
        gps_uart_detach_handles(ctx);
        free(ctx);
        return err;
    }

    err = uart_param_config(ctx->cfg.port, &uart_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config failed: %s", esp_err_to_name(err));
        uart_driver_delete(ctx->cfg.port);
        vSemaphoreDelete(ctx->done_sem);
        vSemaphoreDelete(ctx->fix_mutex);
        gps_uart_detach_handles(ctx);
        free(ctx);
        return err;
    }

    err = uart_set_pin(ctx->cfg.port, ctx->cfg.tx_io_num, ctx->cfg.rx_io_num, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin failed: %s", esp_err_to_name(err));
        uart_driver_delete(ctx->cfg.port);
        vSemaphoreDelete(ctx->done_sem);
        vSemaphoreDelete(ctx->fix_mutex);
        gps_uart_detach_handles(ctx);
        free(ctx);
        return err;
    }

    ctx->stop_requested = false;

    const BaseType_t task_created = xTaskCreate(
        gps_uart_reader_task,
        "gps_uart_reader",
        ctx->cfg.task_stack_size,
        ctx,
        ctx->cfg.task_priority,
        &ctx->task_handle);

    if (task_created != pdPASS) {
        ESP_LOGE(TAG, "Failed to create GPS UART reader task");
        uart_driver_delete(ctx->cfg.port);
        vSemaphoreDelete(ctx->done_sem);
        vSemaphoreDelete(ctx->fix_mutex);
        gps_uart_detach_handles(ctx);
        free(ctx);
        return ESP_ERR_NO_MEM;
    }

    s_active_ctx = ctx;
    if (handle != NULL) {
        *handle = ctx;
    }

    ESP_LOGI(TAG, "GPS UART reader started on port %d (RX GPIO %d, TX GPIO %d)",
             (int)ctx->cfg.port, (int)ctx->cfg.rx_io_num, (int)ctx->cfg.tx_io_num);

    // turn GPS on for a sec
    bool changed = false;
    esp_err_t power_err = gps_uart_set_power_gpio(ctx, true, &changed);
    if (power_err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to turn on GPS power: %s", esp_err_to_name(power_err));
    } else {
        ESP_LOGI(TAG, "GPS power %s", changed ? "enabled" : "already enabled");
    }

    return ESP_OK;
}

esp_err_t gps_uart_set_power(gps_uart_handle_t handle, bool enable)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    bool changed = false;
    esp_err_t err = gps_uart_set_power_gpio(handle, enable, &changed);
    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "GPS power control unavailable (no MCP23017 handle)");
        return err;
    }

    if (err == ESP_OK) {
        if (changed) {
            ESP_LOGI(TAG, "GPS power %s", enable ? "enabled" : "disabled");
        } else {
            ESP_LOGI(TAG, "GPS power already %s", enable ? "enabled" : "disabled");
        }
    }

    return err;
}

esp_err_t gps_uart_get_last_fix(gps_uart_handle_t handle, gps_uart_fix_t *out_fix)
{
    if (handle == NULL || out_fix == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (handle->fix_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(handle->fix_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_FAIL;
    }

    if (!handle->fix_populated) {
        xSemaphoreGive(handle->fix_mutex);
        return ESP_ERR_NOT_FOUND;
    }

    *out_fix = handle->last_fix;

    xSemaphoreGive(handle->fix_mutex);

    return ESP_OK;
}

esp_err_t gps_uart_get_last_zda(gps_uart_handle_t handle, struct tm *out_time, uint64_t *out_age_ms)
{
    if (handle == NULL || out_time == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (handle->fix_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(handle->fix_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_FAIL;
    }

    if (!handle->zda_populated) {
        xSemaphoreGive(handle->fix_mutex);
        return ESP_ERR_NOT_FOUND;
    }

    *out_time = handle->last_zda_time;
    if (out_age_ms != NULL) {
        const uint64_t now_ms = (uint64_t)(esp_timer_get_time() / 1000ULL);
        *out_age_ms = now_ms - handle->last_zda_update_ms;
    }

    xSemaphoreGive(handle->fix_mutex);

    return ESP_OK;
}

esp_err_t gps_uart_shut_off(void)
{
    gps_uart_handle_t ctx = s_active_ctx;

    if (ctx != NULL) {
        esp_err_t err = gps_uart_set_power(ctx, false);
        if (err == ESP_OK) {
            return ESP_OK;
        }
        if (err != ESP_ERR_INVALID_STATE) {
            ESP_LOGW(TAG, "Failed to disable GPS via UART handle: %s", esp_err_to_name(err));
            return err;
        }
        ESP_LOGW(TAG, "GPS handle missing expander reference; attempting direct shutdown");
    }

    app_device_handles_t *handles = app_device_handles_get();
    if (handles == NULL || handles->mcp23017 == NULL) {
        ESP_LOGD(TAG, "GPS shut off skipped; IO expander not initialised");
        return ESP_OK;
    }

    struct gps_uart_context temp_ctx = { 0 };
    temp_ctx.handles = handles;
    temp_ctx.mcp_handle = handles->mcp23017;

    bool changed = false;
    esp_err_t direct_err = gps_uart_set_power_gpio(&temp_ctx, false, &changed);
    if (direct_err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to disable GPS rail directly: %s", esp_err_to_name(direct_err));
        return direct_err;
    }

    ESP_LOGI(TAG, "GPS power %s", changed ? "disabled" : "already disabled");

    /* Extra verification: read back the GPIOs to ensure the expander reports the pin
       driven to the disabled state. If the pin still reads as active (low for
       active-low power rail), attempt a forced write and report the outcome. */
    uint16_t gpio_state = 0;
    esp_err_t rd_err = mcp23017_read_gpio(temp_ctx.mcp_handle, &gpio_state);
    if (rd_err != ESP_OK) {
        ESP_LOGW(TAG, "Unable to read MCP23017 GPIO state for verification: %s", esp_err_to_name(rd_err));
        return ESP_OK;
    }

    if ((gpio_state & GPS_UART_POWER_MASK) == 0) {
        /* Pin still low (active) — try forcing it high */
        ESP_LOGW(TAG, "GPS power pin still active after write; attempting forced disable");
        bool forced_changed = false;
        esp_err_t force_err = mcp23017_write_gpio_mask(temp_ctx.mcp_handle, GPS_UART_POWER_MASK, GPS_UART_POWER_MASK, &forced_changed);
        if (force_err != ESP_OK) {
            ESP_LOGE(TAG, "Forced GPS power disable failed: %s", esp_err_to_name(force_err));
        } else {
            ESP_LOGI(TAG, "Forced GPS power disable %s", forced_changed ? "applied" : "no-change");
        }
    }

    return ESP_OK;
}

esp_err_t gps_uart_turn_off(void)
{
    gps_uart_handle_t ctx = s_active_ctx;
    esp_err_t stop_err = ESP_OK;

    if (ctx != NULL) {
        stop_err = gps_uart_stop(ctx);
        if (stop_err != ESP_OK) {
            ESP_LOGW(TAG, "GPS UART stop failed: %s", esp_err_to_name(stop_err));
        }
    } else {
        ESP_LOGD(TAG, "GPS UART not active; turning off power only");
    }

    esp_err_t power_err = gps_uart_shut_off();

    return stop_err != ESP_OK ? stop_err : power_err;
}

esp_err_t gps_uart_stop(gps_uart_handle_t handle)
{
    gps_uart_handle_t ctx = handle != NULL ? handle : s_active_ctx;

    if (ctx == NULL || ctx != s_active_ctx) {
        return ESP_ERR_INVALID_STATE;
    }

    if (ctx->stop_requested) {
        return ESP_OK;
    }

    ctx->stop_requested = true;

    if (ctx->task_handle != NULL) {
        if (ctx->done_sem != NULL) {
            (void)xSemaphoreTake(ctx->done_sem, portMAX_DELAY);
        }
    }

    uart_driver_delete(ctx->cfg.port);

    /* Reset UART pins to high-impedance to avoid back-powering the GPS module when it
       is unpowered. They will be reconfigured on the next gps_uart_start call. */
    (void)gpio_reset_pin(ctx->cfg.tx_io_num);
    (void)gpio_reset_pin(ctx->cfg.rx_io_num);

    if (ctx->mcp_handle != NULL) {
        bool changed = false;
        esp_err_t pwr_err = gps_uart_set_power_gpio(ctx, false, &changed);
        if (pwr_err != ESP_OK) {
            ESP_LOGW(TAG, "Failed to disable GPS in stop: %s", esp_err_to_name(pwr_err));
        } else {
            ESP_LOGI(TAG, "GPS power %s during stop", changed ? "disabled" : "already disabled");
        }
    }

    if (ctx->done_sem != NULL) {
        vSemaphoreDelete(ctx->done_sem);
    }

    if (ctx->fix_mutex != NULL) {
        vSemaphoreDelete(ctx->fix_mutex);
    }

    s_active_ctx = NULL;

    gps_uart_detach_handles(ctx);

    free(ctx);

    ESP_LOGI(TAG, "GPS UART reader stopped");

    return ESP_OK;
}
