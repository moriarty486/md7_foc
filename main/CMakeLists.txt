idf_component_register(
    SRCS main.cpp motor_control_b.cpp motor_cascade.cpp comm/uart_comm_b.cpp hw/mt6701_ssi.cpp
    INCLUDE_DIRS "."
    REQUIRES espressif__esp_simplefoc driver esp_driver_spi nvs_flash md7_protocol
)
