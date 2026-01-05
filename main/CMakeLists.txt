idf_component_register(SRCS "main.c"
                "app/app_peripherals.c"
                "app/app_self_test.c"
                "app/battery_monitor.c"
                "app/interrupt_dispatcher.c"
                "app/gps_daily_task.c"
                "app/test_mode.c"
            REQUIRES i2c_handler bq25798 gps_uart mcp23017 app_devices ds3231 veml7700 bme280 ads1115 app_nvs app_littlefs packets sx126x_driver node_sync_store node_distance_map
            PRIV_REQUIRES spi_flash driver
            INCLUDE_DIRS "." "app")
