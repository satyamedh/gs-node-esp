#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <time.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double latitude_deg;
    double longitude_deg;
    double speed_knots;
    double course_deg;
    struct tm timestamp;
    uint64_t last_update_ms;
} app_nvs_location_t;

esp_err_t app_nvs_init(void);

esp_err_t app_nvs_store_location(const app_nvs_location_t *location);

esp_err_t app_nvs_load_location(app_nvs_location_t *location, bool *has_entry);

esp_err_t app_nvs_store_installed(bool installed);

esp_err_t app_nvs_load_installed(bool *installed, bool *has_entry);

#ifdef __cplusplus
}
#endif
