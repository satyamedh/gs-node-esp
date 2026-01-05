#include "app_nvs.h"

#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

#define APP_NVS_NAMESPACE "gps"
#define APP_NVS_LOCATION_KEY "last_loc"
#define APP_NVS_INSTALLED_KEY "installed"

static const char *TAG = "app_nvs";

esp_err_t app_nvs_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS partition requires erase (%s)", esp_err_to_name(err));
        ESP_RETURN_ON_ERROR(nvs_flash_erase(), TAG, "nvs_flash_erase failed");
        err = nvs_flash_init();
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_flash_init failed: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "NVS initialised");
    return ESP_OK;
}

esp_err_t app_nvs_store_location(const app_nvs_location_t *location)
{
    if (location == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(APP_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_set_blob(handle, APP_NVS_LOCATION_KEY, location, sizeof(*location));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }

    nvs_close(handle);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Stored location: lat %.6f lon %.6f", location->latitude_deg, location->longitude_deg);
    } else {
        ESP_LOGE(TAG, "Failed to store location: %s", esp_err_to_name(err));
    }

    return err;
}

esp_err_t app_nvs_load_location(app_nvs_location_t *location, bool *has_entry)
{
    if (location == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (has_entry != NULL) {
        *has_entry = false;
    }
    memset(location, 0, sizeof(*location));

    nvs_handle_t handle;
    esp_err_t err = nvs_open(APP_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "Location entry not found");
        return ESP_OK;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return err;
    }

    size_t required_size = sizeof(*location);
    err = nvs_get_blob(handle, APP_NVS_LOCATION_KEY, location, &required_size);
    nvs_close(handle);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "Location entry not found");
        return ESP_OK;
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read location: %s", esp_err_to_name(err));
        return err;
    }

    if (required_size != sizeof(*location)) {
        ESP_LOGW(TAG, "Stored location has unexpected size (%zu)", required_size);
        return ESP_ERR_INVALID_SIZE;
    }

    if (has_entry != NULL) {
        *has_entry = true;
    }

    ESP_LOGI(TAG, "Loaded location: lat %.6f lon %.6f", location->latitude_deg, location->longitude_deg);
    return ESP_OK;
}

esp_err_t app_nvs_store_installed(bool installed)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(APP_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return err;
    }

    const uint8_t value = installed ? 1U : 0U;
    err = nvs_set_u8(handle, APP_NVS_INSTALLED_KEY, value);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }

    nvs_close(handle);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Stored installed flag: %s", installed ? "true" : "false");
    } else {
        ESP_LOGE(TAG, "Failed to store installed flag: %s", esp_err_to_name(err));
    }

    return err;
}

esp_err_t app_nvs_load_installed(bool *installed, bool *has_entry)
{
    if (installed == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    *installed = false;
    if (has_entry != NULL) {
        *has_entry = false;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(APP_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return err;
    }

    uint8_t value = 0U;
    err = nvs_get_u8(handle, APP_NVS_INSTALLED_KEY, &value);
    nvs_close(handle);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read installed flag: %s", esp_err_to_name(err));
        return err;
    }

    *installed = (value != 0U);
    if (has_entry != NULL) {
        *has_entry = true;
    }

    ESP_LOGI(TAG, "Loaded installed flag: %s", *installed ? "true" : "false");
    return ESP_OK;
}
