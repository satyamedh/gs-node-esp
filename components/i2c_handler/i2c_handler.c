#include "i2c_handler.h"

#include "sdkconfig.h"
#include "esp_check.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "freertos/semphr.h"

static const char *TAG = "i2c_handler";

static SemaphoreHandle_t s_bus_mutex = NULL;
static i2c_port_t s_port = I2C_NUM_MAX;
static bool s_initialized = false;
static TickType_t s_default_timeout = portMAX_DELAY;

void i2c_handler_get_config_defaults(i2c_handler_config_t *config)
{
    if (config == NULL) {
        ESP_LOGW(TAG, "Config pointer is NULL; defaults not written");
        return;
    }

    config->port = (i2c_port_t)CONFIG_I2C_HANDLER_DEFAULT_PORT;
    config->sda_io_num = (gpio_num_t)CONFIG_I2C_HANDLER_SDA_GPIO;
    config->scl_io_num = (gpio_num_t)CONFIG_I2C_HANDLER_SCL_GPIO;
    config->sda_pullup_en = CONFIG_I2C_HANDLER_ENABLE_SDA_PULLUP;
    config->scl_pullup_en = CONFIG_I2C_HANDLER_ENABLE_SCL_PULLUP;
    config->clk_speed_hz = CONFIG_I2C_HANDLER_CLK_SPEED_HZ;
    config->rx_buffer_size = CONFIG_I2C_HANDLER_RX_BUFFER_SIZE;
    config->tx_buffer_size = CONFIG_I2C_HANDLER_TX_BUFFER_SIZE;
    config->intr_flags = CONFIG_I2C_HANDLER_INTR_FLAGS;
    if (CONFIG_I2C_HANDLER_DEFAULT_TIMEOUT_MS == 0) {
        config->acquire_timeout_ticks = portMAX_DELAY;
    } else {
        config->acquire_timeout_ticks = pdMS_TO_TICKS(CONFIG_I2C_HANDLER_DEFAULT_TIMEOUT_MS);
    }
}

esp_err_t i2c_handler_init(const i2c_handler_config_t *config)
{
    ESP_RETURN_ON_FALSE(config != NULL, ESP_ERR_INVALID_ARG, TAG, "Config must not be NULL");
    ESP_RETURN_ON_FALSE(!s_initialized, ESP_ERR_INVALID_STATE, TAG, "I2C handler already initialised");

    i2c_config_t i2c_conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = config->sda_io_num,
        .scl_io_num = config->scl_io_num,
        .sda_pullup_en = config->sda_pullup_en ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .scl_pullup_en = config->scl_pullup_en ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .master.clk_speed = config->clk_speed_hz,
        .clk_flags = 0,
    };

    esp_err_t ret = i2c_param_config(config->port, &i2c_conf);
    ESP_RETURN_ON_ERROR(ret, TAG, "Failed to configure I2C peripheral");

    ret = i2c_driver_install(config->port, i2c_conf.mode, config->rx_buffer_size,
                             config->tx_buffer_size, config->intr_flags);
    ESP_RETURN_ON_ERROR(ret, TAG, "Failed to install I2C driver");

    if (s_bus_mutex == NULL) {
        s_bus_mutex = xSemaphoreCreateMutex();
    }

    if (s_bus_mutex == NULL) {
        (void)i2c_driver_delete(config->port);
        return ESP_ERR_NO_MEM;
    }

    s_port = config->port;
    s_initialized = true;
    s_default_timeout = (config->acquire_timeout_ticks == 0) ? portMAX_DELAY : config->acquire_timeout_ticks;

    ESP_LOGI(TAG, "Initialised shared I2C bus on port %d (SDA=%d, SCL=%d, %lu Hz)",
             (int)s_port, (int)config->sda_io_num, (int)config->scl_io_num,
             (unsigned long)config->clk_speed_hz);

    return ESP_OK;
}

esp_err_t i2c_handler_deinit(void)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    if (s_bus_mutex != NULL) {
        vSemaphoreDelete(s_bus_mutex);
        s_bus_mutex = NULL;
    }

    esp_err_t ret = i2c_driver_delete(s_port);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to delete I2C driver: %s", esp_err_to_name(ret));
        return ret;
    }

    s_port = I2C_NUM_MAX;
    s_default_timeout = portMAX_DELAY;
    s_initialized = false;

    return ESP_OK;
}

i2c_port_t i2c_handler_get_port(void)
{
    return s_initialized ? s_port : I2C_NUM_MAX;
}

esp_err_t i2c_handler_acquire_bus(TickType_t ticks_to_wait)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Handler not initialised");
    if (s_bus_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    TickType_t wait_time = (ticks_to_wait == 0) ? s_default_timeout : ticks_to_wait;
    if (xSemaphoreTake(s_bus_mutex, wait_time) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    return ESP_OK;
}

void i2c_handler_release_bus(void)
{
    if (!s_initialized || s_bus_mutex == NULL) {
        return;
    }

    (void)xSemaphoreGive(s_bus_mutex);
}

esp_err_t i2c_handler_cmd_begin(i2c_cmd_handle_t cmd, TickType_t ticks_to_wait)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Handler not initialised");

    TickType_t wait_time = (ticks_to_wait == 0) ? s_default_timeout : ticks_to_wait;
    return i2c_master_cmd_begin(s_port, cmd, wait_time);
}

TickType_t i2c_handler_get_default_timeout(void)
{
    return s_default_timeout;
}
