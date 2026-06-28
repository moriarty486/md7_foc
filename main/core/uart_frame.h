/*
 * uart_frame.h — Shared UART framing protocol (Boards A, B, C)
 *
 * All three ESP32 boards use the same wire format over UART:
 *   SYNC (0xAA) | LEN | CMD | DATA[0..N] | CHECKSUM
 *
 * LEN = 1 + data_length (includes CMD byte).
 * CHECKSUM = XOR of LEN, CMD, and all DATA bytes.
 *
 * Include this header instead of defining FRAME_SYNC /
 * FRAME_MAX_DATA locally in each UART comm module.
 */

#ifndef UART_FRAME_H
#define UART_FRAME_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── Frame constants ───────────────────────────── */
#define UART_FRAME_SYNC         0xAA
#define UART_FRAME_MAX_DATA     128
#define UART_FRAME_OVERHEAD     3                /* SYNC + LEN + CS */
#define UART_FRAME_MAX_TOTAL    (UART_FRAME_OVERHEAD + 1 + UART_FRAME_MAX_DATA)

/* ── RX state machine states ───────────────────── */
typedef enum {
    UART_RX_WAIT_SYNC = 0,
    UART_RX_WAIT_LENGTH,
    UART_RX_WAIT_CMD_DATA,
    UART_RX_WAIT_CHECKSUM
} uart_rx_state_t;

/* ── Inline helpers ────────────────────────────── */

/** Compute XOR checksum over LEN + CMD + DATA[0..data_len-1]. */
static inline uint8_t uart_frame_checksum(uint8_t pkt_len, uint8_t cmd,
                                          const uint8_t *data, size_t data_len)
{
    uint8_t cs = pkt_len;
    cs ^= cmd;
    for (size_t i = 0; i < data_len; i++) {
        cs ^= data[i];
    }
    return cs;
}

/**
 * Assemble a complete frame into `out_buf`.
 * Returns the total frame length written, or 0 on error.
 * `out_buf` must be at least UART_FRAME_MAX_TOTAL bytes.
 */
static inline size_t uart_frame_assemble(uint8_t *out_buf, uint8_t cmd,
                                         const uint8_t *data, size_t data_len)
{
    if (data_len > UART_FRAME_MAX_DATA) return 0;

    uint8_t pkt_len = (uint8_t)(1 + data_len);  /* CMD + DATA */

    out_buf[0] = UART_FRAME_SYNC;
    out_buf[1] = pkt_len;
    out_buf[2] = cmd;
    if (data_len > 0 && data != NULL) {
        memcpy(&out_buf[3], data, data_len);
    }
    out_buf[3 + data_len] = uart_frame_checksum(pkt_len, cmd, data, data_len);

    return (size_t)(4 + data_len);  /* SYNC(1) + LEN(1) + CMD(1) + DATA + CS(1) */
}

#ifdef __cplusplus
}
#endif

#endif /* UART_FRAME_H */
