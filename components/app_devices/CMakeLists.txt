idf_component_register(SRCS "app_devices.c" "app_devices_utils.c"
                       INCLUDE_DIRS "include"
                       REQUIRES mcp23017 tca9548a ds3231 veml7700 bq25798 sx126x_driver)
