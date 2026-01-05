#pragma once

#include "esp_err.h"

/* Start the periodic battery telemetry task. */
esp_err_t battery_monitor_start(void);

/* Stop the telemetry task if it is running. */
esp_err_t battery_monitor_stop(void);
