idf_component_register(SRCS "gps_uart.c"
                       REQUIRES driver app_devices libnmea esp_timer
                       PRIV_REQUIRES freertos
                       INCLUDE_DIRS "include")
