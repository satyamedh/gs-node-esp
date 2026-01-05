idf_component_register(SRCS "bme280.c"
                       INCLUDE_DIRS "include"
                       REQUIRES app_devices i2c_handler tca9548a mcp23017)
