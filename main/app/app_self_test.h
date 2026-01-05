#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

struct app_device_handles;

typedef enum {
    APP_SELF_TEST_COMPONENT_ADS1115 = 0,
    APP_SELF_TEST_COMPONENT_BME280,
    APP_SELF_TEST_COMPONENT_VEML7700,
    APP_SELF_TEST_COMPONENT_DS3231,
    APP_SELF_TEST_COMPONENT_COUNT,
} app_self_test_component_t;

typedef struct {
    const char *name;
    bool executed;
    esp_err_t result;
    char detail[96];
} app_self_test_entry_t;

typedef struct {
    app_self_test_entry_t entries[APP_SELF_TEST_COMPONENT_COUNT];
    size_t total_executed;
    size_t total_failures;
} app_self_test_results_t;

esp_err_t app_self_test_run(struct app_device_handles *handles);
const app_self_test_results_t *app_self_test_get_results(void);
void app_self_test_log_summary(void);

#ifdef __cplusplus
}
#endif
