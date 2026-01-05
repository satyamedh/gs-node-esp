#include "battery_monitor.h"

#include <stdbool.h>
#include <stdint.h>

#include "bq25798.h"

#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "battery_monitor";
static TaskHandle_t s_task_handle = NULL;
static bool s_charge_suspended = false;
static bool s_shutdown_requested = false;

#define VSYS_SHUTDOWN_THRESHOLD_MV 3000u
#define VBUS_ADAPTER_PRESENT_THRESHOLD_MV 3400u
#define IBAT_SUSPEND_THRESHOLD_MA 5
#define VBAT_RESUME_THRESHOLD_MV 4150u
#define IBAT_MIN_SUSPEND_THRESHOLD_MA 0

static void battery_monitor_task(void *arg)
{
    bq25798_ico_status_t last_ico_status = BQ25798_ICO_STATUS_DISABLED;
    bool ico_limit_reported = false;

    bool charging_enabled = true;
    esp_err_t charger_state_err = bq25798_get_charging_enabled(&charging_enabled);
    if (charger_state_err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to read initial charger state: %s", esp_err_to_name(charger_state_err));
    } else {
        s_charge_suspended = !charging_enabled;
    }

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(15000));

        int16_t ibat_ma = 0;
        uint16_t ibus_ma = 0;
        uint16_t vbus_mv = 0;
        uint16_t vbat_mv = 0;
        uint16_t vsys_mv = 0;

        esp_err_t err_ibat = bq25798_read_battery_current_ma(&ibat_ma);
        esp_err_t err_ibus = bq25798_read_input_current_ma(&ibus_ma);
        esp_err_t err_vbus = bq25798_read_vbus_voltage_mv(&vbus_mv);
        esp_err_t err_vbat = bq25798_read_vbat_voltage_mv(&vbat_mv);
        esp_err_t err_vsys = bq25798_read_vsys_voltage_mv(&vsys_mv);

        bq25798_input_status_t input_status = {0};
        esp_err_t err_input = bq25798_get_input_status(&input_status);

        if (err_ibat == ESP_OK && err_ibus == ESP_OK &&
            err_vbus == ESP_OK && err_vbat == ESP_OK && err_vsys == ESP_OK) {
            ESP_LOGI(TAG,
                     "VBUS %u mV, VBAT %u mV, VSYS %u mV, IBUS %u mA, IBAT %d mA",
                     (unsigned)vbus_mv, (unsigned)vbat_mv, (unsigned)vsys_mv,
                     (unsigned)ibus_ma, (int)ibat_ma);
        }

        if (err_input != ESP_OK) {
            ESP_LOGW(TAG, "Failed to read input status: %s", esp_err_to_name(err_input));
        } else {
            ESP_LOGD(TAG, "Input status vbus=%d ac1=%d ac2=%d",
                     input_status.vbus_present, input_status.ac1_present, input_status.ac2_present);
        }

        if (err_vbus != ESP_OK) {
            ESP_LOGW(TAG, "Failed to read VBUS: %s", esp_err_to_name(err_vbus));
        }
        if (err_vbat != ESP_OK) {
            ESP_LOGW(TAG, "Failed to read VBAT: %s", esp_err_to_name(err_vbat));
        }
        if (err_vsys != ESP_OK) {
            ESP_LOGW(TAG, "Failed to read VSYS: %s", esp_err_to_name(err_vsys));
        }
        if (err_ibus != ESP_OK) {
            ESP_LOGW(TAG, "Failed to read IBUS: %s", esp_err_to_name(err_ibus));
        }
        if (err_ibat != ESP_OK) {
            ESP_LOGW(TAG, "Failed to read IBAT: %s", esp_err_to_name(err_ibat));
        }

        if ((err_input == ESP_OK) && (err_ibat == ESP_OK)) {
            const bool source_present = input_status.vbus_present ||
                                        input_status.ac1_present ||
                                        input_status.ac2_present;

            if (!s_charge_suspended &&
                (ibat_ma > IBAT_MIN_SUSPEND_THRESHOLD_MA) &&
                (ibat_ma < IBAT_SUSPEND_THRESHOLD_MA)) {
                esp_err_t disable_err = bq25798_set_charging_enabled(false);
                if (disable_err == ESP_OK) {
                    s_charge_suspended = true;
                    ESP_LOGI(TAG,
                             "Charging suspended: IBAT=%d mA within %d-%d mA window",
                             (int)ibat_ma,
                             (int)IBAT_MIN_SUSPEND_THRESHOLD_MA,
                             (int)IBAT_SUSPEND_THRESHOLD_MA);
                } else {
                    ESP_LOGW(TAG, "Failed to suspend charging: %s", esp_err_to_name(disable_err));
                }
            } else if (s_charge_suspended && source_present &&
                       (err_vbat == ESP_OK) && (vbat_mv < VBAT_RESUME_THRESHOLD_MV)) {
                esp_err_t enable_err = bq25798_set_charging_enabled(true);
                if (enable_err == ESP_OK) {
                    s_charge_suspended = false;
                    ESP_LOGI(TAG,
                             "Charging re-enabled: VBAT=%u mV below %u mV with source present",
                             (unsigned)vbat_mv,
                             (unsigned)VBAT_RESUME_THRESHOLD_MV);
                } else {
                    ESP_LOGW(TAG, "Failed to re-enable charging: %s", esp_err_to_name(enable_err));
                }
            }
        }

        bq25798_ico_status_t ico_status = BQ25798_ICO_STATUS_DISABLED;
        esp_err_t status_err = bq25798_get_ico_status(&ico_status);
        if (status_err != ESP_OK) {
            ESP_LOGW(TAG, "Failed to read ICO status: %s", esp_err_to_name(status_err));
        } else {
            if (ico_status != last_ico_status) {
                switch (ico_status) {
                case BQ25798_ICO_STATUS_DISABLED:
                    ESP_LOGI(TAG, "ICO disabled");
                    break;
                case BQ25798_ICO_STATUS_IN_PROGRESS:
                    ESP_LOGI(TAG, "ICO optimisation running");
                    break;
                case BQ25798_ICO_STATUS_COMPLETE:
                    ESP_LOGI(TAG, "ICO optimisation complete");
                    break;
                case BQ25798_ICO_STATUS_RESERVED:
                default:
                    ESP_LOGW(TAG, "ICO status reserved value %d", (int)ico_status);
                    break;
                }
            }

            if (ico_status == BQ25798_ICO_STATUS_COMPLETE && !ico_limit_reported) {
                uint16_t ico_current_ma = 0;
                esp_err_t limit_err = bq25798_read_ico_current_limit_ma(&ico_current_ma);
                if (limit_err == ESP_OK) {
                    ESP_LOGI(TAG, "ICO input current limit %u mA", (unsigned)ico_current_ma);
                    bool flag_set = false;
                    esp_err_t flag_err = bq25798_get_ico_flag(&flag_set);
                    if (flag_err == ESP_OK && flag_set) {
                        ESP_LOGI(TAG, "ICO flag asserted");
                        esp_err_t clear_err = bq25798_clear_ico_flag();
                        if (clear_err != ESP_OK) {
                            ESP_LOGW(TAG, "Failed to clear ICO flag: %s", esp_err_to_name(clear_err));
                        }
                    }
                    ico_limit_reported = true;
                } else {
                    ESP_LOGW(TAG, "Failed to read ICO current limit: %s", esp_err_to_name(limit_err));
                }
            } else if (ico_status != BQ25798_ICO_STATUS_COMPLETE) {
                ico_limit_reported = false;
            }

            last_ico_status = ico_status;
        }

        if (!s_shutdown_requested && err_input == ESP_OK && err_vsys == ESP_OK) {
            bool no_adapter_present = !input_status.vbus_present && !input_status.ac1_present && !input_status.ac2_present;
            bool vbus_below_threshold = (err_vbus == ESP_OK) ? (vbus_mv < VBUS_ADAPTER_PRESENT_THRESHOLD_MV) : true;

            if (no_adapter_present && vbus_below_threshold && vsys_mv < VSYS_SHUTDOWN_THRESHOLD_MV) {
                esp_err_t shutdown_err = bq25798_enter_shutdown_mode();
                if (shutdown_err == ESP_OK) {
                    s_shutdown_requested = true;
                    ESP_LOGW(TAG, "Entering charger shutdown: VSYS=%u mV, VBUS=%u mV", (unsigned)vsys_mv, (unsigned)vbus_mv);
                } else {
                    ESP_LOGE(TAG, "Failed to request shutdown: %s", esp_err_to_name(shutdown_err));
                }
            }
        }
    }
}

esp_err_t battery_monitor_start(void)
{
    if (s_task_handle != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    BaseType_t created = xTaskCreate(battery_monitor_task, "battery_monitor", 4096, NULL,
                                     tskIDLE_PRIORITY + 2, &s_task_handle);
    if (created != pdPASS) {
        s_task_handle = NULL;
        ESP_LOGE(TAG, "Failed to create battery monitor task");
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

esp_err_t battery_monitor_stop(void)
{
    if (s_task_handle == NULL) {
        return ESP_OK;
    }

    TaskHandle_t handle = s_task_handle;
    s_task_handle = NULL;
    vTaskDelete(handle);
    ESP_LOGI(TAG, "Battery monitor task stopped");
    return ESP_OK;
}
