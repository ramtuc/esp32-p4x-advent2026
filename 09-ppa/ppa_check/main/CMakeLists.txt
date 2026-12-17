idf_component_register(SRCS "main.c"
                       PRIV_REQUIRES esp_driver_ppa esp_driver_usb_serial_jtag vfs esp_timer esp_psram esp_rom freertos heap log
                       INCLUDE_DIRS "")
