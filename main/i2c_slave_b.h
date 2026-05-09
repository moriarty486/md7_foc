/*
 * i2c_slave_b.h — Board B I²C Slave Handler
 *
 * Listens at address 0x09 on the shared I²C bus.
 * Receives motor commands from Board A (master).
 */
#pragma once
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Initialize I²C slave on shared bus at address 0x09 (I2C_ADDR_MOTOR).
 *  Must be called before any other I²C operations.
 */
esp_err_t i2c_slave_b_init(void);

#ifdef __cplusplus
}
#endif