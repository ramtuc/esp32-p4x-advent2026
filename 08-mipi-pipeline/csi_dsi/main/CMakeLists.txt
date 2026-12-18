idf_component_register(SRCS "main.c"
                       PRIV_REQUIRES esp_driver_cam esp_driver_isp esp_lcd esp_driver_i2c esp_driver_gpio
                                     esp_hw_support esp_mm esp_timer esp_psram freertos
                       INCLUDE_DIRS "")
