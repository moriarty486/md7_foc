/*
 * uart_comm_b.h — Board B UART Communication Handler
 *
 * Replaces the I²C slave on GPIO16/GPIO4 with UART:
 *   GPIO16 (RX) ← Board A TX (GPIO3)
 *   GPIO4 (TX) → Board A RX (GPIO46)
 *
 * Frame format (binary, little‑endian where applicable):
 *   SYNC (0xAA) | LENGTH (1B) | CMD (1B) | DATA… | CHECKSUM (1B)
 *   CHECKSUM = XOR of LENGTH, CMD, and all DATA bytes.
 *   LENGTH = 1 + number of DATA bytes (i.e. CMD + DATA).
 */

#pragma once

#include "esp_err.h"
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Initialise UART1 for inter-board communication.
 *
 * @param baud_rate  Baud rate (e.g. 921600)
 * @return ESP_OK on success
 */
esp_err_t uart_comm_b_init(uint32_t baud_rate);

/** Publish whether both motors completed FOC initialization successfully. */
void uart_comm_b_set_ready(bool ready);

/** Return true only after both motor control tasks are running. */
bool uart_comm_b_is_ready(void);

/** True after READY was acknowledged to Board A and its replay window elapsed. */
bool uart_comm_b_status_enabled(void);

/**
 * Send a response frame back to Board A.
 *
 * @param cmd     Command byte (echo of the received command)
 * @param data    Payload bytes (may be NULL if len == 0)
 * @param len     Number of payload bytes
 * @return ESP_OK on success
 */
esp_err_t uart_comm_b_send_response(uint8_t cmd, const uint8_t *data,
                                    size_t len);

/**
 * Send an unsolicited command frame to Board A.
 * Same wire format as send_response but for Board B → Board A notifications
 * (e.g. octave shift events from the haptic knob).
 *
 * @param cmd     Command byte
 * @param data    Payload bytes (may be NULL if len == 0)
 * @param len     Number of payload bytes
 * @return ESP_OK on success
 */
esp_err_t uart_comm_b_send_command(uint8_t cmd, const uint8_t *data,
                                   size_t len);

#ifdef __cplusplus
}
#endif