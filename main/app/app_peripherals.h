#pragma once

#include "esp_err.h"

#include "app_devices.h"

/* Initialise shared peripherals and store device handles for other components. */
esp_err_t app_peripherals_init(app_device_handles_t *handles);
