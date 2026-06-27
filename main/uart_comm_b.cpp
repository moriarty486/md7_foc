/*
 * uart_comm_b.cpp — Board B UART Communication Implementation
 *
 * Replaces the I²C slave. Receives framed motor commands from Board A
 * on GPIO16 (RX, from Board A TX/GPIO3) and sends responses on GPIO4
 * (TX, to Board A RX/GPIO46).
 *
 * Frame format (binary):
 *   SYNC (0xAA) | LENGTH (1B) | CMD (1B) | DATA… | CHECKSUM (1B)
 *
 * LENGTH = 1 + number of DATA bytes (CMD byte is counted).
 * CHECKSUM = XOR of LENGTH, CMD, and all DATA bytes.
 */

#include "uart_comm_b.h"
#include "i2c_protocol.h"
#include "motor_control_b.h"
#include "pin_config_b.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include <string.h>

/* ── Auto-positioning flag from main.cpp ── */
extern bool s_m0_auto_positioning;
extern bool s_m0_octave_frozen;
extern int64_t s_m0_override_ts;
extern bool s_m0_new_target;

static const char *TAG = "UART_COMM_B";

/* ── UART configuration ──────────────────────────── */
#define UART_PORT           UART_NUM_1
#define UART_TX_PIN         PIN_UART_TX     /* GPIO4 → Board A RX */
#define UART_RX_PIN         PIN_UART_RX     /* GPIO16 ← Board A TX */
#define UART_BAUD_DEFAULT   115200
#define UART_BUF_SIZE       1024

/* ── Frame constants ─────────────────────────────── */
#define FRAME_SYNC          0xAA
#define FRAME_OVERHEAD      3     /* SYNC + LENGTH + CHECKSUM */
#define FRAME_MAX_DATA      128   /* max payload after CMD */
#define FRAME_MAX_TOTAL     (FRAME_OVERHEAD + 1 + FRAME_MAX_DATA)

/* ── Receive state machine ───────────────────────── */
typedef enum {
    RX_WAIT_SYNC = 0,
    RX_WAIT_LENGTH,
    RX_WAIT_CMD_DATA,
    RX_WAIT_CHECKSUM,
} rx_state_t;

static uint8_t         s_rx_buf[FRAME_MAX_TOTAL];
static volatile rx_state_t s_rx_state = RX_WAIT_SYNC;
static volatile uint8_t    s_rx_len_remaining; /* bytes left to collect */
static volatile uint8_t    s_frame_len;        /* LENGTH field value */
static volatile uint8_t    s_frame_cmd;        /* CMD byte */
static volatile uint8_t *  s_rx_write_ptr;

/* ── Debug counters ──────────────────────────────── */
static volatile uint32_t s_dbg_frames_ok;
static volatile uint32_t s_dbg_frames_cs_err;
static volatile uint32_t s_dbg_bytes_rx;

/* ── Command handler table ───────────────────────── */
typedef struct {
    uint8_t cmd;
    uint8_t expected_len;  /* total bytes including command byte */
} cmd_info_t;

static const cmd_info_t s_cmd_table[] = {
    {CMD_SET_MOTOR_ANGLE,   4},   /* CMD + motor + angle_hi + angle_lo */
    {CMD_READ_MOTOR_ANGLE,  2},   /* CMD + motor */
    {CMD_SET_MOTOR_MODE,    3},   /* CMD + motor + mode */
    {CMD_SET_MOTOR_TORQUE,  3},   /* CMD + motor + torque */
    {CMD_SET_MOTOR_DETENTS, 3},   /* CMD + motor + detents */
    {CMD_READ_BOTH_ANGLES,  1},   /* CMD only */
    {CMD_OCTAVE_SHIFT,      2},   /* CMD + octave (signed int8) */
    {CMD_CALIBRATE_ZERO,    1},   /* CMD only */
    {CMD_SNAP_TO_ZERO,      2},   /* CMD + motor_mask */
    {CMD_PING,              1},   /* CMD only */
};

/* ── Command handler ─────────────────────────────── */
static void handle_command(uint8_t cmd, const uint8_t *data, size_t data_len)
{
    if (cmd == CMD_PING) {
        ESP_LOGI(TAG, "<<< HEARTBEAT ping from Board A, sending PONG >>>");
        uart_comm_b_send_response(CMD_PONG, NULL, 0);
        return;
    }

    for (size_t i = 0; i < sizeof(s_cmd_table) / sizeof(s_cmd_table[0]); i++) {
        if (s_cmd_table[i].cmd != cmd) continue;

        if ((data_len + 1) < s_cmd_table[i].expected_len) {
            ESP_LOGW(TAG, "Short frame cmd=0x%02X got=%u need=%u",
                     cmd, (unsigned)(data_len + 1),
                     s_cmd_table[i].expected_len);
            return;
        }

        switch (cmd) {
        case CMD_SET_MOTOR_ANGLE: {
            uint8_t  motor = data[0];
            uint16_t angle = (uint16_t)((data[1] << 8) | data[2]);
            int64_t now_ms = esp_timer_get_time() / 1000;

            /* Ignore SET_ANGLE for 500ms after manual override —
             * prevents in-flight angle commands from re-enabling
             * auto-positioning right after the user grabbed the knob. */
            if (motor == 0 && s_m0_override_ts != 0) {
                int64_t since_override = esp_timer_get_time() - s_m0_override_ts;
                if (since_override < 500000) {
                    ESP_LOGI(TAG, "SET_ANGLE ignored (override cooldown %lldus)",
                             since_override);
                    break;
                }
                s_m0_override_ts = 0;  /* cooldown expired, resume normal */
            }

            printf("[MOTOR] %lld SET_ANGLE motor=%u angle=%u centideg (%.2f°)\n",
                   now_ms, motor, angle, (double)(angle / 100.0f));
            ESP_LOGI(TAG, "SET_ANGLE motor=%u angle=%u (%.2f°)", motor, angle,
                     (double)(angle / 100.0f));
            /* Signal auto-positioning active for M0 */
            if (motor == 0) {
                s_m0_auto_positioning = true;
                s_m0_octave_frozen = true;
                s_m0_new_target = true;  /* reset error detector for this new angle */
            }
            motor_control_set_target_angle(motor, angle);
            break;
        }
        case CMD_READ_MOTOR_ANGLE: {
            uint8_t motor = data[0];
            float deg = motor_control_get_angle_deg(motor);
            uint16_t angle_raw = (uint16_t)(deg * 100.0f);  /* 0.01° resolution */
            uint8_t resp[2] = {
                (uint8_t)((angle_raw >> 8) & 0xFF),
                (uint8_t)(angle_raw & 0xFF)
            };
            ESP_LOGI(TAG, "READ_ANGLE motor=%u → %.1f°", motor, (double)deg);
            uart_comm_b_send_response(cmd, resp, sizeof(resp));
            break;
        }
        case CMD_SET_MOTOR_MODE: {
            uint8_t motor = data[0];
            motor_mode_t mode = (motor_mode_t)data[1];
            ESP_LOGI(TAG, "SET_MODE motor=%u mode=%u", motor, (unsigned)mode);
            motor_control_set_mode(motor, mode);
            break;
        }
        case CMD_SET_MOTOR_TORQUE: {
            uint8_t motor = data[0];
            int8_t torque = (int8_t)data[1];
            ESP_LOGI(TAG, "SET_TORQUE motor=%u torque=%d%%", motor, torque);
            motor_control_set_torque(motor, torque);
            break;
        }
        case CMD_SET_MOTOR_DETENTS: {
            uint8_t motor = data[0];
            uint8_t detents = data[1];
            motor_control_set_detents(motor, detents);
            break;
        }
        case CMD_READ_BOTH_ANGLES: {
            float m0_deg, m1_deg;
            motor_control_get_both_angles_deg(&m0_deg, &m1_deg);
            uint16_t a0 = (uint16_t)(m0_deg * 100.0f);
            uint16_t a1 = (uint16_t)(m1_deg * 100.0f);
            uint8_t resp4[4] = {
                (uint8_t)((a0 >> 8) & 0xFF),
                (uint8_t)(a0 & 0xFF),
                (uint8_t)((a1 >> 8) & 0xFF),
                (uint8_t)(a1 & 0xFF)
            };
            ESP_LOGI(TAG, "READ_BOTH_ANGLES → M0=%.1f° M1=%.1f°",
                     (double)m0_deg, (double)m1_deg);
            uart_comm_b_send_response(cmd, resp4, sizeof(resp4));
            break;
        }
        case CMD_OCTAVE_SHIFT: {
            int8_t octave = (int8_t)data[0];
            ESP_LOGI(TAG, "OCTAVE_SHIFT from Board A: %d (sync)", octave);
            break;
        }
        case CMD_CALIBRATE_ZERO:
            ESP_LOGW(TAG, "!!! CMD_CALIBRATE_ZERO (0x18) received !!!");
            motor_control_calibrate_zero();
            break;
        case CMD_SNAP_TO_ZERO: {
            uint8_t mask = data[0];
            ESP_LOGW(TAG, "!!! CMD_SNAP_TO_ZERO mask=0x%02X !!!", mask);
            motor_control_snap_to_zero(mask);
            break;
        }
        default:
            break;
        }
        return;
    }

    ESP_LOGW(TAG, "Unknown command: 0x%02X", cmd);
}

/* ── UART event task ─────────────────────────────── */
static void uart_event_task(void *pvParameters)
{
    (void)pvParameters;
    ESP_LOGI(TAG, "UART event task started");

    uint8_t byte;
    static uint8_t cmd_buf[FRAME_MAX_DATA + 1]; /* CMD + DATA */
    static uint8_t cmd_data_len;

    for (;;) {
        /* Read one byte at a time (blocking) */
        int len = uart_read_bytes(UART_PORT, &byte, 1, pdMS_TO_TICKS(500));
        if (len != 1) continue;

        s_dbg_bytes_rx++;
        ESP_LOGI(TAG, "RX byte: 0x%02X", byte);

        switch (s_rx_state) {

        case RX_WAIT_SYNC:
            if (byte == FRAME_SYNC) {
                s_rx_state = RX_WAIT_LENGTH;
            }
            break;

        case RX_WAIT_LENGTH:
            if (byte >= 1 && byte <= (FRAME_MAX_DATA + 1)) {
                s_frame_len = byte;
                cmd_data_len = 0;
                s_rx_len_remaining = byte;
                s_rx_state = RX_WAIT_CMD_DATA;
            } else {
                ESP_LOGW(TAG, "Bad frame length: %u", byte);
                s_rx_state = RX_WAIT_SYNC;
            }
            break;

        case RX_WAIT_CMD_DATA:
            cmd_buf[cmd_data_len++] = byte;
            s_rx_len_remaining--;

            if (s_rx_len_remaining == 0) {
                s_rx_state = RX_WAIT_CHECKSUM;
            }
            break;

        case RX_WAIT_CHECKSUM: {
            /* Verify checksum */
            uint8_t calc = s_frame_len;
            for (uint8_t i = 0; i < cmd_data_len; i++) {
                calc ^= cmd_buf[i];
            }

            if (byte == calc) {
                s_dbg_frames_ok++;
                uint8_t cmd = cmd_buf[0];
                uint8_t *data_ptr = (cmd_data_len > 1) ? &cmd_buf[1] : NULL;
                size_t  data_ln  = (cmd_data_len > 0) ? (cmd_data_len - 1) : 0;

                ESP_LOGI(TAG, "RX frame OK cmd=0x%02X datalen=%u",
                         cmd, (unsigned)data_ln);
                handle_command(cmd, data_ptr, data_ln);
            } else {
                s_dbg_frames_cs_err++;
                ESP_LOGW(TAG, "Checksum mismatch: calc=0x%02X rx=0x%02X",
                         calc, byte);
            }
            s_rx_state = RX_WAIT_SYNC;
            break;
        }
        }
    }
}

/* ── Periodic debug stats task ───────────────────── */
static void uart_stats_task(void *pvParameters)
{
    (void)pvParameters;
    uint32_t last_ms = 0;

    for (;;) {
        uint32_t now_ms = esp_timer_get_time() / 1000;
        if ((now_ms - last_ms) > 3000) {
            ESP_LOGI(TAG, "=== UART STATS ===");
            ESP_LOGI(TAG, "Bytes RX:   %lu", s_dbg_bytes_rx);
            ESP_LOGI(TAG, "Frames OK:  %lu", s_dbg_frames_ok);
            ESP_LOGI(TAG, "CS errors:  %lu", s_dbg_frames_cs_err);
            ESP_LOGI(TAG, "==================");
            last_ms = now_ms;
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* ── Public API ──────────────────────────────────── */

esp_err_t uart_comm_b_init(uint32_t baud_rate)
{
    if (baud_rate == 0) {
        baud_rate = UART_BAUD_DEFAULT;
    }

    uart_config_t uart_config = {
        .baud_rate           = (int)baud_rate,
        .data_bits           = UART_DATA_8_BITS,
        .parity              = UART_PARITY_DISABLE,
        .stop_bits           = UART_STOP_BITS_1,
        .flow_ctrl           = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .source_clk          = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_param_config(UART_PORT, &uart_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config failed: %s", esp_err_to_name(err));
        return err;
    }

    err = uart_set_pin(UART_PORT, UART_TX_PIN, UART_RX_PIN,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin failed: %s", esp_err_to_name(err));
        return err;
    }

    /* TX floating (driven by UART), RX pulled UP to hold idle HIGH */
    gpio_set_pull_mode((gpio_num_t)UART_TX_PIN, GPIO_FLOATING);
    gpio_set_pull_mode((gpio_num_t)UART_RX_PIN, GPIO_PULLUP_ONLY);

    err = uart_driver_install(UART_PORT, UART_BUF_SIZE, UART_BUF_SIZE,
                               0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install failed: %s", esp_err_to_name(err));
        return err;
    }

    /* Reset receive state machine */
    s_rx_state = RX_WAIT_SYNC;

    /* Launch UART event processing task */
    BaseType_t ret = xTaskCreate(uart_event_task, "uart_evt",
                                   4096, NULL, 4, NULL);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create UART event task");
        uart_driver_delete(UART_PORT);
        return ESP_ERR_NO_MEM;
    }

    /* Launch stats task */
    ret = xTaskCreate(uart_stats_task, "uart_stats",
                        2048, NULL, 2, NULL);
    if (ret != pdPASS) {
        ESP_LOGW(TAG, "Stats task not created (non-fatal)");
    }

    ESP_LOGI(TAG, "UART%d ready: TX=IO%d RX=IO%d baud=%lu",
             UART_PORT, UART_TX_PIN, UART_RX_PIN, (unsigned long)baud_rate);
    return ESP_OK;
}

esp_err_t uart_comm_b_send_command(uint8_t cmd, const uint8_t *data,
                                   size_t len)
{
    if (len > FRAME_MAX_DATA) {
        ESP_LOGE(TAG, "Command data too long: %u > %u",
                 (unsigned)len, FRAME_MAX_DATA);
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t frame[FRAME_MAX_TOTAL];
    size_t frame_len = 0;

    /* SYNC */
    frame[frame_len++] = FRAME_SYNC;

    /* LENGTH = CMD + DATA */
    uint8_t pkt_len = (uint8_t)(1 + len);
    frame[frame_len++] = pkt_len;

    /* CMD */
    frame[frame_len++] = cmd;

    /* DATA */
    if (len > 0 && data != NULL) {
        memcpy(&frame[frame_len], data, len);
        frame_len += len;
    }

    /* CHECKSUM = XOR of LENGTH + CMD + DATA */
    uint8_t checksum = pkt_len;
    checksum ^= cmd;
    for (size_t i = 0; i < len; i++) {
        checksum ^= data[i];
    }
    frame[frame_len++] = checksum;

    int sent = uart_write_bytes(UART_PORT, (const char *)frame, frame_len);
    if (sent != (int)frame_len) {
        ESP_LOGE(TAG, "uart_write_bytes short: %d/%u", sent, (unsigned)frame_len);
        return ESP_FAIL;
    }

    return ESP_OK;
}

esp_err_t uart_comm_b_send_response(uint8_t cmd, const uint8_t *data,
                                    size_t len)
{
    /* Same wire format as send_command */
    return uart_comm_b_send_command(cmd, data, len);
}