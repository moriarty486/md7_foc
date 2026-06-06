idf_component_register(
    SRCS main.cpp uart_comm_b.cpp motor_control_b.cpp mt6701_ssi.cpp
    INCLUDE_DIRS "."
    REQUIRES espressif__esp_simplefoc driver esp_driver_spi nvs_flash
)
