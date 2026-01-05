idf_component_register(SRCS "veml7700.c"
                       INCLUDE_DIRS "include"
                       REQUIRES i2c_handler tca9548a)
