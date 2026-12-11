idf_component_register(
    SRCS "main.cpp"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_gpio esp_driver_i2c esp_driver_ledc esp_driver_uart
                  esp_driver_usb_serial_jtag esp_hal_usb esp_timer esp_wifi esp_event esp_netif
                  esp_http_server nvs_flash spi_flash bootloader_support
)
target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_20)
