idf_component_register(SRCS "spi_slave_link_main.c" "control.c"
                       PRIV_REQUIRES esp_driver_spi esp_driver_gpio esp_driver_gptimer esp_timer
                       INCLUDE_DIRS "")
