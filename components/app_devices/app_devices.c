#include "app_devices.h"

static app_device_handles_t g_device_handles;

app_device_handles_t *app_device_handles_get(void)
{
    return &g_device_handles;
}

void app_device_handles_clear(app_device_handles_t *handles)
{
    if (handles == NULL) {
        return;
    }

    handles->tca9548a = NULL;
    handles->ds3231 = NULL;
    handles->veml7700 = NULL;
    handles->bme280 = NULL;
    handles->ads1115 = NULL;
    handles->mcp23017 = NULL;
    handles->gps_uart = NULL;
    handles->sx126x_hal_ctx = NULL;
    handles->last_mcp23017_int.flags = 0;
    handles->last_mcp23017_int.captured = 0;
    handles->last_bq25798_flags.charger_flag0 = 0;
    handles->last_bq25798_flags.charger_flag1 = 0;
    handles->last_bq25798_flags.charger_flag2 = 0;
    handles->last_bq25798_flags.charger_flag3 = 0;
    handles->last_bq25798_flags.fault_flag0 = 0;
    handles->last_bq25798_flags.fault_flag1 = 0;
}

