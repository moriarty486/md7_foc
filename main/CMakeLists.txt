idf_component_register(
    SRCS main.cpp i2c_slave_b.c
    INCLUDE_DIRS "."
    REQUIRES espressif__esp_simplefoc driver
)
