idf_component_register(SRCS "main.c"
                       PRIV_REQUIRES esp_driver_cam esp_driver_isp esp_lcd esp_driver_i2c esp_driver_gpio
                                     esp_driver_usb_serial_jtag vfs esp_hw_support esp_mm esp_timer esp_psram
                                     freertos heap log
                       INCLUDE_DIRS "")

# idf.py -D LOOP_TRIALS=200 build のように渡した値を、main.c の #define にする
foreach(opt LOOP_ROW0 LOOP_ROW1 LOOP_EXPOSURE LOOP_GAIN LOOP_TRIALS DUMP_FRAME)
    if(DEFINED ${opt})
        target_compile_definitions(${COMPONENT_LIB} PRIVATE ${opt}=${${opt}})
    endif()
endforeach()
