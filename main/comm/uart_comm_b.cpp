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

#include "comm/uart_comm_b.h"
#include "fw_version.h"
#include "md7_protocol.h"
#include "motor_control_b.h"
#include "motor_cascade.h"
#include "core/pin_config_b.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include <atomic>
#include <math.h>
#include <string.h>

static const char *TAG = "UART_COMM_B";
static std::atomic<bool> s_motors_ready{false};
static std::atomic<uint32_t> s_status_enable_at_ms{UINT32_MAX};
static std::atomic<uint32_t> s_last_ping_ms{0};
static std::atomic<bool> s_calibration_running{false};

static void calibration_task(void *arg)
{
    (void)arg;
    motor_control_calibrate_zero();
    s_calibration_running.store(false, std::memory_order_release);
    vTaskDelete(NULL);
}

/* ── UART configuration ──────────────────────────── */
#define UART_PORT           UART_NUM_1
#define UART_TX_PIN         PIN_UART_TX     /* GPIO4 → Board A RX */
#define UART_RX_PIN         PIN_UART_RX     /* GPIO16 ← Board A TX */
#define UART_BAUD_DEFAULT   460800
#define UART_BUF_SIZE       1024

/* ── Frame format — see md7_uart_frame.h ─────────────── */
#include "md7_uart_frame.h"
#define FRAME_OVERHEAD      UART_FRAME_OVERHEAD

/* ── Receive state machine ───────────────────────── */
typedef uart_rx_state_t rx_state_t;

static rx_state_t s_rx_state = UART_RX_WAIT_SYNC;
static uint8_t s_rx_len_remaining;
static uint8_t s_frame_len;

/* ── Debug counters ──────────────────────────────── */
static uint32_t s_dbg_frames_ok;
static uint32_t s_dbg_frames_cs_err;
static uint32_t s_dbg_bytes_rx;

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
    {CMD_SET_MOTOR_DETENTS, 4},   /* CMD + motor + detents_hi + detents_lo */
    {CMD_SET_MOTOR_LIMITS,  6},   /* CMD + motor + lo_hi + lo_lo + hi_hi + hi_lo */
    {CMD_READ_BOTH_ANGLES,  1},   /* CMD only */
    {CMD_OCTAVE_SHIFT,      2},   /* CMD + octave (signed int8) */
    {CMD_CALIBRATE_ZERO,    1},   /* CMD only */
    {CMD_SNAP_TO_ZERO,      2},   /* CMD + motor_mask */
    {CMD_BEAT_PULSE,        3},   /* CMD + step + velocity — haptic beat */
    {CMD_LOOPER_CASCADE,    2},   /* CMD + enable (0/1) + optional rolling */
    {CMD_MOTOR_ESTOP,       1},   /* CMD only — accepted before READY */
    {CMD_SET_MOTOR_VELOCITY,4},   /* CMD + motor + signed cdeg/s */
    {CMD_DJ_SPIN,           3},   /* CMD + motor + on/off — Board B owns the spin */
    {CMD_DIAG_MOTOR,        2},   /* CMD + motor — factory encoder/motion self-test */
    {CMD_DIAG_MOTOR_DRIVE,  2},   /* CMD + motor — factory per-phase drive response */
    {CMD_UART_TEST,         4},   /* CMD + seq_hi + seq_lo + (payload ≥ 1) — min len */
    {CMD_FW_VERSION,        1},   /* CMD only — Board A asks for the build id */
    {CMD_PING,              1},   /* CMD only */
};

/* ── Command handler ─────────────────────────────── */
static void handle_command(uint8_t cmd, const uint8_t *data, size_t data_len)
{
    if (cmd == CMD_PING) {
        if (s_motors_ready.load(std::memory_order_acquire)) {
            uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
            uint32_t last_ping_ms = s_last_ping_ms.load(std::memory_order_acquire);
            bool new_session = last_ping_ms == 0 ||
                               (uint32_t)(now_ms - last_ping_ms) > 2000;
            if (new_session) {
                /* Publish the gate before PONG can wake Board A's replay. */
                s_status_enable_at_ms.store(now_ms + 1500,
                                            std::memory_order_release);
            }
            if (uart_comm_b_send_response(CMD_PONG, NULL, 0) == ESP_OK) {
                s_last_ping_ms.store(now_ms, std::memory_order_release);
            } else if (new_session) {
                s_status_enable_at_ms.store(UINT32_MAX,
                                            std::memory_order_release);
            }
        }
        return;
    }

    if (cmd == CMD_MOTOR_ESTOP) {
        ESP_LOGE(TAG, "MOTOR E-STOP received");
        motor_control_latch_fault();
        uart_comm_b_set_ready(false);
        return;
    }

    /* Board A replays its complete motor table after the first PONG. */
    if (!s_motors_ready.load(std::memory_order_acquire)) return;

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
            ESP_LOGI(TAG, "SET_ANGLE motor=%u angle=%u (%.2f°)", motor, angle,
                     (double)(angle / 100.0f));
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
        case CMD_SET_MOTOR_VELOCITY: {
            uint8_t motor = data[0];
            int16_t centideg_s = (int16_t)(((uint16_t)data[1] << 8) | data[2]);
            float rad_s = (float)centideg_s * 0.000174532925f;
            /* Signed velocity is user-frame: "forward" stays forward
             * whichever way the phase wires are connected. */
            rad_s *= (float)motor_control_user_sign(motor);
            motor_control_set_velocity(motor, rad_s);
            break;
        }
        case CMD_DJ_SPIN: {
            uint8_t motor = data[0];
            motor_control_set_dj_spin(motor, data[1] != 0);
            break;
        }
        case CMD_FW_VERSION: {
            /* Identifies this board on Board A's diagnostics page.  Static
             * and read-only, so it is answered from the UART task. */
            uint8_t resp[3] = { FW_VERSION_MAJOR, FW_VERSION_MINOR,
                                FW_VERSION_PATCH };
            ESP_LOGI(TAG, "FW_VERSION → %u.%u.%u", resp[0], resp[1], resp[2]);
            uart_comm_b_send_response(cmd, resp, sizeof(resp));
            break;
        }
        case CMD_DIAG_MOTOR: {
            /* Factory self-test readback: encoder field status + health +
             * motion snapshot.  Read-only, safe from the UART task. */
            uint8_t motor = data[0];
            uint8_t field_status = 0;
            bool healthy = false;
            float angle_deg = 0.0f;
            float velocity_rad_s = 0.0f;
            bool ok = motor_control_get_diag(motor, &field_status, &healthy,
                                             &angle_deg, &velocity_rad_s);
            uint16_t angle_cdeg = 0;
            int16_t velocity_cdeg_s = 0;
            if (ok) {
                float angle = fmodf(angle_deg, 360.0f);
                if (angle < 0.0f) angle += 360.0f;
                angle_cdeg = (uint16_t)(angle * 100.0f);
                velocity_cdeg_s = (int16_t)(velocity_rad_s * 18000.0f /
                                            (float)M_PI);
            }
            uint8_t resp[7] = {
                motor,
                (uint8_t)(field_status & 0x0F),
                (uint8_t)(healthy ? 1 : 0),
                (uint8_t)((angle_cdeg >> 8) & 0xFF),
                (uint8_t)(angle_cdeg & 0xFF),
                (uint8_t)(((uint16_t)velocity_cdeg_s >> 8) & 0xFF),
                (uint8_t)((uint16_t)velocity_cdeg_s & 0xFF)
            };
            ESP_LOGI(TAG, "DIAG motor=%u status=0x%X healthy=%d angle=%.1f°",
                     motor, field_status, (int)healthy, (double)angle_deg);
            uart_comm_b_send_response(cmd, resp, sizeof(resp));
            break;
        }
        case CMD_DIAG_MOTOR_DRIVE: {
            /* Factory drive test: per-phase winding/drive response.
             * Parks both FOC tasks and drives the phases (~1.2 s) — must
             * not run concurrently with another motor command. */
            uint8_t motor = data[0];
            uint8_t ok_bits = 0;
            uint16_t resp_mrad[3] = { 0, 0, 0 };
            bool done = motor_control_measure_drive(motor, &ok_bits,
                                                    resp_mrad);
            uint8_t resp[8] = {
                motor,
                (uint8_t)(done ? ok_bits : 0),
                (uint8_t)((resp_mrad[0] >> 8) & 0xFF), (uint8_t)(resp_mrad[0] & 0xFF),
                (uint8_t)((resp_mrad[1] >> 8) & 0xFF), (uint8_t)(resp_mrad[1] & 0xFF),
                (uint8_t)((resp_mrad[2] >> 8) & 0xFF), (uint8_t)(resp_mrad[2] & 0xFF)
            };
            uart_comm_b_send_response(cmd, resp, sizeof(resp));
            break;
        }
        case CMD_SET_MOTOR_DETENTS: {
            uint8_t motor = data[0];
            uint16_t detents = (uint16_t)(((uint16_t)data[1] << 8) | data[2]);
            motor_control_set_detents(motor, detents);
            break;
        }
        case CMD_SET_MOTOR_LIMITS: {
            uint8_t motor = data[0];
            uint16_t lo = (uint16_t)(((uint16_t)data[1] << 8) | data[2]);
            uint16_t hi = (uint16_t)(((uint16_t)data[3] << 8) | data[4]);
            motor_control_set_limits(motor, lo, hi);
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
            if (!s_calibration_running.exchange(true,
                                                std::memory_order_acq_rel)) {
                BaseType_t created = xTaskCreate(
                    calibration_task, "motor_cal", 4096, NULL, 3, NULL);
                if (created != pdPASS) {
                    s_calibration_running.store(false,
                                                std::memory_order_release);
                    ESP_LOGE(TAG, "Calibration task creation failed");
                }
            } else {
                ESP_LOGW(TAG, "Calibration already running");
            }
            break;
        case CMD_SNAP_TO_ZERO: {
            uint8_t mask = data[0];
            ESP_LOGW(TAG, "!!! CMD_SNAP_TO_ZERO mask=0x%02X !!!", mask);
            motor_control_snap_to_zero(mask);
            break;
        }
        case CMD_BEAT_PULSE: {
            /* Beat advance: deterministic one-detent step via detent
             * spring-hold.  The motor ALWAYS tries to advance — even
             * while the user grabs the disc.  The encoder notch is the
             * only step authority (Board A follows it). */
            motor_cascade_note_beat();
            if (motor_cascade_is_active()) {
                motor_control_beat_advance(1);
                ESP_LOGI(TAG, "[SYNC] BEAT advance M1");
            }
            break;
        }
        case CMD_LOOPER_CASCADE: {
            /* Board A enables/disables M0→M1 cascade for drum looper */
            bool enable = (data[0] != 0);
            if (enable) {
                motor_control_set_detents(0, 4);
                motor_control_set_detents(1, 16);
                motor_control_set_mode(0, MOTOR_MODE_DETENT);
                motor_control_set_mode(1, MOTOR_MODE_DETENT);
                motor_cascade_set_active(true);
            } else {
                motor_cascade_set_active(false);
                /* Leave no beat spring-hold behind when looper exits */
                motor_control_release_to_detent(1);
            }
            ESP_LOGI(TAG, "Looper cascade %s", enable ? "ENABLED" : "DISABLED");
            /* Send ACK: [CMD, enable, ok=1] */
            uint8_t ack[2] = { data[0], 1 };
            uart_comm_b_send_response(CMD_LOOPER_CASCADE_ACK, ack, 2);
            break;
        }
        case CMD_MOTOR_ESTOP:
            /* Handled before READY and before table dispatch above. */
            break;
        case CMD_UART_TEST:
            if (data_len >= 2) {
                uart_comm_b_send_response(CMD_UART_TEST_ACK, data, data_len);
                printf("[TEST] echo seq=%d\n",
                       (int)(data[0] | (data[1] << 8)));
            }
            break;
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
    static uint8_t cmd_buf[UART_FRAME_MAX_DATA + 1]; /* CMD + DATA */
    static uint8_t cmd_data_len;

    for (;;) {
        /* Read one byte at a time (blocking) */
        int len = uart_read_bytes(UART_PORT, &byte, 1, pdMS_TO_TICKS(500));
        if (len != 1) continue;

        s_dbg_bytes_rx++;
        /* ESP_LOGI(TAG, "RX byte: 0x%02X", byte); */

        switch (s_rx_state) {

        case UART_RX_WAIT_SYNC:
            if (byte == UART_FRAME_SYNC) {
                s_rx_state = UART_RX_WAIT_LENGTH;
            }
            break;

        case UART_RX_WAIT_LENGTH:
            if (byte >= 1 && byte <= (UART_FRAME_MAX_DATA + 1)) {
                s_frame_len = byte;
                cmd_data_len = 0;
                s_rx_len_remaining = byte;
                s_rx_state = UART_RX_WAIT_CMD_DATA;
            } else {
                ESP_LOGW(TAG, "Bad frame length: %u", byte);
                s_rx_state = UART_RX_WAIT_SYNC;
            }
            break;

        case UART_RX_WAIT_CMD_DATA:
            cmd_buf[cmd_data_len++] = byte;
            s_rx_len_remaining--;

            if (s_rx_len_remaining == 0) {
                s_rx_state = UART_RX_WAIT_CHECKSUM;
            }
            break;

        case UART_RX_WAIT_CHECKSUM: {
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

                /* ESP_LOGI(TAG, "RX frame OK cmd=0x%02X datalen=%u", cmd, (unsigned)data_ln); */
                handle_command(cmd, data_ptr, data_ln);
            } else {
                s_dbg_frames_cs_err++;
                ESP_LOGW(TAG, "Checksum mismatch: calc=0x%02X rx=0x%02X",
                         calc, byte);
            }
            s_rx_state = UART_RX_WAIT_SYNC;
            break;
        }
        }
    }
}

/* ── Public API ──────────────────────────────────── */

void uart_comm_b_set_ready(bool ready)
{
    if (!ready) {
        s_status_enable_at_ms.store(UINT32_MAX, std::memory_order_release);
        s_last_ping_ms.store(0, std::memory_order_release);
    }
    s_motors_ready.store(ready, std::memory_order_release);
}

bool uart_comm_b_is_ready(void)
{
    return s_motors_ready.load(std::memory_order_acquire);
}

bool uart_comm_b_status_enabled(void)
{
    if (!s_motors_ready.load(std::memory_order_acquire)) return false;
    uint32_t enable_at = s_status_enable_at_ms.load(std::memory_order_acquire);
    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    return enable_at != UINT32_MAX && (int32_t)(now_ms - enable_at) >= 0;
}

esp_err_t uart_comm_b_init(uint32_t baud_rate)
{
    if (baud_rate == 0) {
        baud_rate = UART_BAUD_DEFAULT;
    }

    uart_config_t uart_config = {};
    uart_config.baud_rate = (int)baud_rate;
    uart_config.data_bits = UART_DATA_8_BITS;
    uart_config.parity = UART_PARITY_DISABLE;
    uart_config.stop_bits = UART_STOP_BITS_1;
    uart_config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uart_config.rx_flow_ctrl_thresh = 0;
    uart_config.source_clk = UART_SCLK_DEFAULT;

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
    s_rx_state = UART_RX_WAIT_SYNC;

    /* Launch UART event processing task */
    BaseType_t ret = xTaskCreate(uart_event_task, "uart_evt",
                                   4096, NULL, 4, NULL);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create UART event task");
        uart_driver_delete(UART_PORT);
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "UART%d ready: TX=IO%d RX=IO%d baud=%lu",
             UART_PORT, UART_TX_PIN, UART_RX_PIN, (unsigned long)baud_rate);
    return ESP_OK;
}

esp_err_t uart_comm_b_send_command(uint8_t cmd, const uint8_t *data,
                                   size_t len)
{
    if (len > UART_FRAME_MAX_DATA) {
        ESP_LOGE(TAG, "Command data too long: %u > %u",
                 (unsigned)len, UART_FRAME_MAX_DATA);
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t frame[UART_FRAME_MAX_TOTAL];
    size_t frame_len = 0;

    /* SYNC */
    frame[frame_len++] = UART_FRAME_SYNC;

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