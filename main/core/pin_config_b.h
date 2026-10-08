/*
 * pin_config_b.h — Board B Motor Controller Pin Definitions
 * Project: esp_stock_idf_foc (ESP32)
 *
 * All pin assignments verified against schematic and locked.
 * DO NOT modify without hardware design review.
 */
#pragma once

/* ── UART Inter-Board Communication (UART1) ── */
/* RX=GPIO16 ← Board A TX (GPIO3), TX=GPIO4 → Board A RX (GPIO46) */
#define PIN_UART_RX           16
#define PIN_UART_TX           4

/* ── Motor 0 MT6701QT Encoder — SSI (SPI2_HOST) ── */
/* A/DO→SDA(GPIO19)  B/CLK→SCL(GPIO18)  Z/CSN→IO21 */
#define PIN_M0_ENCODER_SDA   19          /* DO  — MISO (data from sensor)  */
#define PIN_M0_ENCODER_SCL   18          /* CLK — SCLK (clock to sensor)   */
#define PIN_M0_ENCODER_CSN   21          /* CSN — chip select, active low  */

/* ── Motor 1 MT6701QT Encoder — SSI (SPI3_HOST) ── */
/* A/DO→SDA(GPIO23)  B/CLK→SCL(GPIO5)   Z/CSN→IO22 */
#define PIN_M1_ENCODER_SDA   23          /* DO  — MISO (data from sensor)  */
#define PIN_M1_ENCODER_SCL   5           /* CLK — SCLK (clock to sensor)   */
#define PIN_M1_ENCODER_CSN   22          /* CSN — chip select, active low  */

/* ── Motor current sense — NOT POPULATED ─────────────────────────
 * The INA181A1 amplifiers and their shunts are not fitted on this board, so
 * no firmware feature may read current (the ADC pins stay at 0 V).  The
 * schematic reserves these nets if a future revision fits them:
 *   M0: GPIO36 (ADC1_CH0), GPIO39 (ADC1_CH3)
 *   M1: GPIO35 (ADC1_CH7), GPIO34 (ADC1_CH6)
 * Motor health is checked by driving the windings and measuring rotor motion
 * instead (motor_control_b.cpp, factory drive test). */

/* ── Motor 0 PWM Outputs ────────────────────────── */
#define PIN_PWM0_A           32
#define PIN_PWM0_B           33
#define PIN_PWM0_C           25

/* ── Motor 1 PWM Outputs ────────────────────────── */
#define PIN_PWM1_A           26
#define PIN_PWM1_B           27
#define PIN_PWM1_C           14