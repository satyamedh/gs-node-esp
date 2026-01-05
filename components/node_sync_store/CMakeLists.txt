idf_component_register(SRCS "node_sync_store.c"
                       INCLUDE_DIRS "include"
                       REQUIRES app_littlefs packets esp_timer freertos)