idf_component_register(SRCS "mcp23017.c"
                       REQUIRES i2c_handler driver
                       INCLUDE_DIRS "include")
