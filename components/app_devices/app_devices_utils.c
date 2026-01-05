#include "app_devices_utils.h"

#include <string.h>

#include "esp_log.h"
#include "i2c_handler.h"

#define I2C_SCAN_MIN_ADDRESS 0x03u
#define I2C_SCAN_MAX_ADDRESS 0x77u

static const char *TAG = "app_devices_utils";

esp_err_t app_devices_scan_i2c_bus(uint8_t *found_addresses, size_t max_addresses, size_t *found_count)
{
    if (found_count != NULL) {
        *found_count = 0;
    }
    if (found_addresses != NULL && max_addresses > 0) {
        memset(found_addresses, 0, max_addresses);
    }

    const i2c_port_t port = i2c_handler_get_port();
    if (port == I2C_NUM_MAX) {
        ESP_LOGE(TAG, "I2C handler not initialised");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = i2c_handler_acquire_bus(0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to acquire I2C bus: %s", esp_err_to_name(err));
        return err;
    }

    size_t recorded = 0;

    for (uint8_t addr = I2C_SCAN_MIN_ADDRESS; addr <= I2C_SCAN_MAX_ADDRESS; ++addr) {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        if (cmd == NULL) {
            err = ESP_ERR_NO_MEM;
            break;
        }

        esp_err_t cmd_err = i2c_master_start(cmd);
        if (cmd_err == ESP_OK) {
            cmd_err = i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
        }
        if (cmd_err == ESP_OK) {
            cmd_err = i2c_master_stop(cmd);
        }

        if (cmd_err == ESP_OK) {
            cmd_err = i2c_handler_cmd_begin(cmd, 0);
        }

        i2c_cmd_link_delete(cmd);

        if (cmd_err == ESP_OK) {
            ESP_LOGI(TAG, "Device ACK at 0x%02X", addr);
            if (found_addresses != NULL && recorded < max_addresses) {
                found_addresses[recorded] = addr;
            }
            ++recorded;
        }
    }

    i2c_handler_release_bus();

    if (found_count != NULL) {
        *found_count = recorded;
    }

    return err;
}
