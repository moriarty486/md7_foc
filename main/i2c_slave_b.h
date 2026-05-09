/*
 * i2c_slave_b.h — Board B I²C Slave Handler
 *
 * Software I²C slave that listens on configurable pins.
 * Both ESP32 hardware I²C controllers remain free for AS5600 encoders.
 *
 * Primary API (Arduino Wire‑style):
 *   i2c_slave_begin(SLAVE_ADDR, SDA_PIN, SCL_PIN, FREQ)
 *
 * Back‑compatible shortcut:
 *   i2c_slave_b_init()  — uses defaults from pin_config_b.h
 */
#pragma once
#include "esp_err.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Initialise the software I²C slave.
 *
 * Mimics the Arduino Wire library call:
 *   Wire.begin(SLAVE_ADDR, SDA_PIN, SCL_PIN, FREQ)
 *
 * Uses GPIO interrupts to implement a bit‑banged I²C slave so that
 * both hardware I²C ports remain available for the AS5600 sensors.
 *
 * @param address  7‑bit I²C slave address (e.g. I2C_ADDR_MOTOR = 0x09)
 * @param sda_pin  GPIO pin for SDA (must support open‑drain mode)
 * @param scl_pin  GPIO pin for SCL (input only — master drives clock)
 * @param freq     Bus frequency in Hz (100000 standard, 400000 fast)
 * @return         ESP_OK on success
 */
esp_err_t i2c_slave_begin(uint8_t address, int sda_pin, int scl_pin,
                           uint32_t freq);

/**
 * Initialise I²C slave with the default Board B pin configuration.
 * Shortcut that calls i2c_slave_begin(0x09, IO16, IO17, 100000).
 */
esp_err_t i2c_slave_b_init(void);

#ifdef __cplusplus
}
#endif