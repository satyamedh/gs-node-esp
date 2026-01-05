#include "app_littlefs.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "esp_check.h"
#include "esp_littlefs.h"
#include "esp_log.h"

static const char *TAG = "app_littlefs";
static bool s_is_mounted = false;

static esp_err_t errno_to_esp_err(int errnum)
{
    switch (errnum) {
        case 0:
            return ESP_OK;
        case ENOENT:
            return ESP_ERR_NOT_FOUND;
        case ENOMEM:
        case ENOSPC:
            return ESP_ERR_NO_MEM;
        case EINVAL:
            return ESP_ERR_INVALID_ARG;
        case EACCES:
        case EPERM:
        case EROFS:
            return ESP_ERR_INVALID_STATE;
        default:
            return ESP_FAIL;
    }
}

static esp_err_t build_full_path(const char *relative_path, char *buffer, size_t buffer_len)
{
    ESP_RETURN_ON_FALSE(relative_path != NULL, ESP_ERR_INVALID_ARG, TAG, "relative path is NULL");
    ESP_RETURN_ON_FALSE(buffer != NULL, ESP_ERR_INVALID_ARG, TAG, "output buffer is NULL");
    ESP_RETURN_ON_FALSE(buffer_len > 0, ESP_ERR_INVALID_SIZE, TAG, "buffer length is zero");

    const char *suffix = relative_path;
    while (*suffix == '/') {
        suffix++;
    }

    ESP_RETURN_ON_FALSE(*suffix != '\0', ESP_ERR_INVALID_ARG, TAG, "relative path is empty");

    int written = snprintf(buffer, buffer_len, "%s/%s", APP_LITTLEFS_BASE_PATH, suffix);
    ESP_RETURN_ON_FALSE(written > 0 && (size_t)written < buffer_len,
                        ESP_ERR_INVALID_SIZE,
                        TAG,
                        "resolved path truncated");

    return ESP_OK;
}

void app_littlefs_get_default_mount_config(app_littlefs_mount_config_t *config)
{
    if (config == NULL) {
        return;
    }

    config->format_if_mount_failed = true;
}

esp_err_t app_littlefs_mount(const app_littlefs_mount_config_t *config)
{
    if (s_is_mounted) {
        ESP_LOGD(TAG, "LittleFS already mounted at %s", APP_LITTLEFS_BASE_PATH);
        return ESP_OK;
    }

    app_littlefs_mount_config_t cfg = {
        .format_if_mount_failed = true,
    };

    if (config != NULL) {
        cfg = *config;
    }

    esp_vfs_littlefs_conf_t conf = {
        .base_path = APP_LITTLEFS_BASE_PATH,
        .partition_label = APP_LITTLEFS_PARTITION_LABEL,
        .format_if_mount_failed = cfg.format_if_mount_failed,
        .dont_mount = false,
    };

    esp_err_t err = esp_vfs_littlefs_register(&conf);
    if (err != ESP_OK) {
        if (err == ESP_FAIL) {
            ESP_LOGE(TAG, "LittleFS mount or format failed");
        } else if (err == ESP_ERR_NOT_FOUND) {
            ESP_LOGE(TAG, "Partition '%s' not found", APP_LITTLEFS_PARTITION_LABEL);
        } else {
            ESP_LOGE(TAG, "esp_vfs_littlefs_register failed: %s", esp_err_to_name(err));
        }
        return err;
    }

    s_is_mounted = true;

    size_t total = 0;
    size_t used = 0;
    err = esp_littlefs_info(APP_LITTLEFS_PARTITION_LABEL, &total, &used);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "LittleFS mounted (%u bytes total, %u bytes used)",
                 (unsigned)total, (unsigned)used);
    } else {
        ESP_LOGW(TAG, "Failed to query LittleFS usage: %s", esp_err_to_name(err));
    }

    return ESP_OK;
}

esp_err_t app_littlefs_unmount(void)
{
    ESP_RETURN_ON_FALSE(s_is_mounted, ESP_ERR_INVALID_STATE, TAG, "LittleFS not mounted");

    esp_err_t err = esp_vfs_littlefs_unregister(APP_LITTLEFS_PARTITION_LABEL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LittleFS unmount failed: %s", esp_err_to_name(err));
        return err;
    }

    s_is_mounted = false;
    ESP_LOGI(TAG, "LittleFS unmounted");
    return ESP_OK;
}

bool app_littlefs_is_mounted(void)
{
    return s_is_mounted;
}

esp_err_t app_littlefs_get_usage(size_t *total_bytes, size_t *used_bytes)
{
    ESP_RETURN_ON_FALSE(s_is_mounted, ESP_ERR_INVALID_STATE, TAG, "LittleFS not mounted");

    size_t total = 0;
    size_t used = 0;
    esp_err_t err = esp_littlefs_info(APP_LITTLEFS_PARTITION_LABEL, &total, &used);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_littlefs_info failed: %s", esp_err_to_name(err));
        return err;
    }

    if (total_bytes != NULL) {
        *total_bytes = total;
    }

    if (used_bytes != NULL) {
        *used_bytes = used;
    }

    return ESP_OK;
}

esp_err_t app_littlefs_write_text_file(const char *relative_path, const char *text)
{
    ESP_RETURN_ON_FALSE(s_is_mounted, ESP_ERR_INVALID_STATE, TAG, "LittleFS not mounted");

    char path[APP_LITTLEFS_MAX_PATH_LEN];
    esp_err_t err = build_full_path(relative_path, path, sizeof(path));
    if (err != ESP_OK) {
        return err;
    }

    FILE *file = fopen(path, "w");
    if (file == NULL) {
        int errnum = errno;
        ESP_LOGE(TAG, "Failed to open '%s' for writing (errno %d)", path, errnum);
        return errno_to_esp_err(errnum);
    }

    size_t length = (text != NULL) ? strlen(text) : 0U;
    if (length > 0) {
        size_t written = fwrite(text, 1, length, file);
        if (written != length) {
            int errnum = ferror(file) ? errno : EIO;
            ESP_LOGE(TAG, "Failed to write '%s' (errno %d)", path, errnum);
            fclose(file);
            return errno_to_esp_err(errnum);
        }
    }

    if (fclose(file) != 0) {
        int errnum = errno;
        ESP_LOGW(TAG, "fclose failed for '%s' (errno %d)", path, errnum);
    }

    ESP_LOGI(TAG, "Stored %u bytes at '%s'", (unsigned)length, path);
    return ESP_OK;
}

esp_err_t app_littlefs_read_text_file(const char *relative_path,
                                      char *buffer,
                                      size_t buffer_size,
                                      size_t *out_length)
{
    ESP_RETURN_ON_FALSE(s_is_mounted, ESP_ERR_INVALID_STATE, TAG, "LittleFS not mounted");
    ESP_RETURN_ON_FALSE(buffer != NULL, ESP_ERR_INVALID_ARG, TAG, "output buffer is NULL");
    ESP_RETURN_ON_FALSE(buffer_size > 0, ESP_ERR_INVALID_SIZE, TAG, "buffer length is zero");

    char path[APP_LITTLEFS_MAX_PATH_LEN];
    esp_err_t err = build_full_path(relative_path, path, sizeof(path));
    if (err != ESP_OK) {
        return err;
    }

    FILE *file = fopen(path, "r");
    if (file == NULL) {
        int errnum = errno;
        ESP_LOGE(TAG, "Failed to open '%s' for reading (errno %d)", path, errnum);
        return errno_to_esp_err(errnum);
    }

    size_t read_total = fread(buffer, 1, buffer_size - 1, file);
    if (ferror(file)) {
        int errnum = errno;
        ESP_LOGE(TAG, "Failed to read '%s' (errno %d)", path, errnum);
        fclose(file);
        return errno_to_esp_err(errnum);
    }

    buffer[read_total] = '\0';

    if (out_length != NULL) {
        *out_length = read_total;
    }

    if (!feof(file)) {
        fclose(file);
        ESP_LOGW(TAG, "Read buffer too small for '%s' (%u bytes provided)",
                 path,
                 (unsigned)buffer_size);
        return ESP_ERR_INVALID_SIZE;
    }

    if (fclose(file) != 0) {
        int errnum = errno;
        ESP_LOGW(TAG, "fclose failed for '%s' (errno %d)", path, errnum);
    }

    return ESP_OK;
}

esp_err_t app_littlefs_read_text_file_exact(const char *relative_path,
                                            const char *expected_text)
{
    ESP_RETURN_ON_FALSE(expected_text != NULL, ESP_ERR_INVALID_ARG, TAG, "expected text is NULL");

    char buffer[APP_LITTLEFS_MAX_PATH_LEN];
    size_t out_len = 0;
    esp_err_t err = app_littlefs_read_text_file(relative_path, buffer, sizeof(buffer), &out_len);
    if (err != ESP_OK) {
        return err;
    }

    if (strcmp(buffer, expected_text) != 0) {
        ESP_LOGW(TAG,
                 "Content mismatch for '%s': expected '%s' got '%s'",
                 relative_path,
                 expected_text,
                 buffer);
        return ESP_ERR_INVALID_RESPONSE;
    }

    return ESP_OK;
}
