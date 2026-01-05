idf_component_register(SRCS "ds3231.c"
                       INCLUDE_DIRS "include"
                       REQUIRES i2c_handler tca9548a)
