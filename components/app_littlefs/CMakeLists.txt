idf_component_register(SRCS "app_littlefs.c"
                       INCLUDE_DIRS "include"
                       REQUIRES joltwallet__littlefs)

set(_app_littlefs_partition_label "storage")

if(NOT WIN32)
    littlefs_create_partition_image(${_app_littlefs_partition_label} flash_data FLASH_IN_PROJECT)
else()
    message(STATUS "Skipping LittleFS partition image generation on Windows host; upload the image manually if needed")
endif()
