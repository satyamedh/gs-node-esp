idf_component_register(SRCS "packets_payload_sensor_data.c" "packets_payload_sync.c" "packets_payload_install.c" "packets_payload_install_resp.c" "mesh_packet.c"
                       INCLUDE_DIRS "include"
                       REQUIRES app_devices ads1115 bme280 bq25798 ds3231 gps_uart veml7700)
