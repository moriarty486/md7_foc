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

/**
 * Get the timestamp (us) of the last received BEAT_PULSE.
 * Returns 0 if no beat has ever been received.
 * Used by the main loop to detect PLAY→PAUSE and release motors.
 */
int64_t uart_comm_b_last_beat_us(void);

/**
 * Reset beat-pulse tracking state (prev step → uninitialised).
 * Call when releasing motors back to detent after a beat timeout.
 */
void uart_comm_b_reset_beat_tracking(void);

#ifdef __cplusplus
}
#endif