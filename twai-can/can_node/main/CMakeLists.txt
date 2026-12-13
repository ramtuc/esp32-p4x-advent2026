idf_component_register(SRCS "can_node_main.c"
                       PRIV_REQUIRES esp_driver_twai esp_driver_gpio esp_timer
                       INCLUDE_DIRS "")
