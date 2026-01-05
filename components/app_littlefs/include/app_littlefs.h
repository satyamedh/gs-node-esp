#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define APP_LITTLEFS_BASE_PATH "/littlefs"
#define APP_LITTLEFS_PARTITION_LABEL "storage"
#define APP_LITTLEFS_MAX_PATH_LEN 128

typedef struct {
    bool format_if_mount_failed;
} app_littlefs_mount_config_t;

void app_littlefs_get_default_mount_config(app_littlefs_mount_config_t *config);
esp_err_t app_littlefs_mount(const app_littlefs_mount_config_t *config);
esp_err_t app_littlefs_unmount(void);
bool app_littlefs_is_mounted(void);
esp_err_t app_littlefs_get_usage(size_t *total_bytes, size_t *used_bytes);
esp_err_t app_littlefs_write_text_file(const char *relative_path, const char *text);
esp_err_t app_littlefs_read_text_file(const char *relative_path,
                                      char *buffer,
                                      size_t buffer_size,
                                      size_t *out_length);
esp_err_t app_littlefs_read_text_file_exact(const char *relative_path,
                                            const char *expected_text);

#ifdef __cplusplus
}
#endif
