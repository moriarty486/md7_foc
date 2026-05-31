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

/* ── Motor 0 Current Sense (INA181) ─────────────── */
#define PIN_CURRENT0_A       ADC_CHANNEL_0  /* SENSOR_VN */
#define PIN_CURRENT0_B       ADC_CHANNEL_3  /* SENSOR_VP */

/* ── Motor 1 Current Sense (INA181) ─────────────── */
#define PIN_CURRENT1_A       ADC_CHANNEL_7  /* IO35 */
#define PIN_CURRENT1_B       ADC_CHANNEL_6  /* IO34 */

/* ── Motor 0 PWM Outputs ────────────────────────── */
#define PIN_PWM0_A           32
#define PIN_PWM0_B           33
#define PIN_PWM0_C           25

/* ── Motor 1 PWM Outputs ────────────────────────── */
#define PIN_PWM1_A           26
#define PIN_PWM1_B           27
#define PIN_PWM1_C           14