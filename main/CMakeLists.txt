idf_component_register(
    SRCS main.cpp uart_comm_b.cpp
    INCLUDE_DIRS "."
    REQUIRES espressif__esp_simplefoc driver
)
