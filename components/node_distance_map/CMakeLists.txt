idf_component_register(SRCS "node_distance_map.c"
                       INCLUDE_DIRS "include"
                       REQUIRES app_littlefs node_sync_store packets)