/*
 * i2c_slave_b.cpp — Board B I²C Slave Implementation (Arduino Wire Library)
 *
 * Listens at 0x09 on the I²C bus (IO16=SDA, IO17=SCL).
 * Receives motor commands from Board A (master).
 *
 * Uses Arduino Wire library in slave mode:
 *   Wire.begin(SLAVE_ADDR, SDA_PIN, SCL_PIN, FREQ)
 *
 * ── Hardware I²C peripheral usage ──
 * Wire (I2C_NUM_0) is consumed by this slave on IO16/IO17.
 * If other devices also use I2C_NUM_0 (e.g. AS5600 sensor on IO18/IO19),
 * they must be moved to I2C_NUM_1 or share the bus with matching addresses.
 */

#include "i2c_slave_b.h"
#include "i2c_protocol.h"
#include "pin_config_b.h"

#include <Wire.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static const char *TAG = "I2C_SLAVE_B";

/* ── I²C slave parameters ────────────────────────── */
#define SW_I2C_SDA         PIN_SW_I2C_SDA       /* IO16 */
#define SW_I2C_SCL         PIN_SW_I2C_SCL       /* IO17 */
#define SW_I2C_SLAVE_ADDR  I2C_ADDR_MOTOR       /* 0x09 */
#define SW_I2C_FREQ        100000               /* 100 kHz */

/* ── Receive buffer ──────────────────────────────── */
#define RX_BUF_LEN          128
static uint8_t  s_rx_buf[RX_BUF_LEN];
static volatile uint8_t s_rx_len;

/* ── Queue to wake the processing task ───────────── */
static QueueHandle_t s_rx_queue = NULL;

/* ── Debug counters ──────────────────────────────── */
static volatile uint32_t s_dbg_rx_events;
static volatile uint32_t s_dbg_queue_sent;
static volatile uint32_t s_dbg_queue_full;

/* ── Command handler table ───────────────────────── */
typedef struct {
    uint8_t cmd;
    uint8_t expected_len;  /* total bytes including command byte */
} cmd_info_t;

static const cmd_info_t s_cmd_table[] = {
    {CMD_SET_MOTOR_ANGLE,   4},
    {CMD_READ_MOTOR_ANGLE,  1},
    {CMD_SET_MOTOR_MODE,    2},
    {CMD_SET_MOTOR_TORQUE,  2},
    {CMD_SET_MOTOR_DETENTS, 2},
    {CMD_READ_BOTH_ANGLES,  1},
    {CMD_OCTAVE_SHIFT,      2},
};

/* ── Command handler ─────────────────────────────── */
static void handle_command(const uint8_t *data, size_t len)
{
    if (len < 1) return;

    uint8_t cmd = data[0];

    /* Heartbeat / ping */
    if (cmd == CMD_PING) {
        ESP_LOGI(TAG, "<<< HEARTBEAT received from master >>>");
        return;
    }

    for (size_t i = 0; i < sizeof(s_cmd_table) / sizeof(s_cmd_table[0]); i++) {
        if (s_cmd_table[i].cmd == cmd) {
            if (len < s_cmd_table[i].expected_len) return;

            switch (cmd) {
            case CMD_SET_MOTOR_ANGLE:
                ESP_LOGI(TAG, "CMD_SET_MOTOR_ANGLE motor=%d angle=%d",
                         data[1], (int)((data[2] << 8
                break;
            case CMD_SET_MOTOR_MODE:
                ESP_LOGI(TAG, "CMD_SET_MOTOR_MODE motor=%d mode=%d",
                         data[1], data[2]);
                break;
            case CMD_SET_MOTOR_TORQUE:
                ESP_LOGI(TAG, "CMD_SET_MOTOR_TORQUE motor=%d torque=%d",
                         data[1], data[2]);
                break;
            case CMD_SET_MOTOR_DETENTS:
                ESP_LOGI(TAG, "CMD_SET_MOTOR_DETENTS motor=%d detents=%d",
                         data[1], data[2]);
                break;
            case CMD_READ_MOTOR_ANGLE:
            case CMD_READ_BOTH_ANGLES:
                ESP_LOGI(TAG, "CMD_READ_ANGLE %s",
                         cmd == CMD_READ_BOTH_ANGLES ? "both" : "single");
                break;
            default:
                break;
            }
            return;
        }
    }

    ESP_LOGW(TAG, "Unknown command: 0x%02X", cmd);
}

/* ── Wire.onReceive callback ───────────────────────
 * Called from I²C ISR context when master writes to our address.
 * Reads all available bytes into the RX buffer, then wakes the
 * processing task via queue.
 */
static void onReceive(int numBytes)
{
    (void)numBytes;

    s_dbg_rx_events++;
    s_rx_len = 0;

    while (Wire.available() && s_rx_len < RX_BUF_LEN) {
        s_rx_buf[s_rx_len++] = (uint8_t)Wire.read();
    }

    /* Wake the processing task */
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    uint8_t dummy = 1;
    if (xQueueSendFromISR(s_rx_queue, &dummy,
                          &xHigherPriorityTaskWoken) == pdTRUE) {
        s_dbg_queue_sent++;
    } else {
        s_dbg_queue_full++;
    }

    if (xHigherPriorityTaskWoken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

/* ── Wire.onRequest callback ───────────────────────
 * Called when master reads from our address.
 * Stub — fill in with sensor data as needed.
 */
static void onRequest(void)
{
    /* Respond with 0x00 for now; replace with actual angle data.
     * Example: Wire.write(angle_hi); Wire.write(angle_lo);
     */
    Wire.write((uint8_t)0x00);
}

/* ── Processing task ─────────────────────────────── */
static void i2c_slave_task(void *pvParameters)
{
    (void)pvParameters;
    ESP_LOGI(TAG, "I²C slave task started (Arduino Wire)");

    uint8_t   dummy;
    uint32_t  last_report_ms = 0;

    for (;;) {
        if (xQueueReceive(s_rx_queue, &dummy, pdMS_TO_TICKS(2000)) == pdTRUE) {
            if (s_rx_len > 0 && s_rx_len <= RX_BUF_LEN) {
                ESP_LOGI(TAG, "RX %d bytes: [0x%02X 0x%02X ...]",
                         s_rx_len, s_rx_buf[0],
                         s_rx_len > 1 ? s_rx_buf[1] : 0);
                handle_command(s_rx_buf, s_rx_len);
            }
        }

        /* Periodic debug report */
        uint32_t now_ms = esp_timer_get_time() / 1000;
        if ((now_ms - last_report_ms) > 3000) {
            ESP_LOGI(TAG, "=== DEBUG STATS ===");
            ESP_LOGI(TAG, "RX events:      %lu", s_dbg_rx_events);
            ESP_LOGI(TAG, "Queue sent:     %lu (full=%lu)",
                     s_dbg_queue_sent, s_dbg_queue_full);
            ESP_LOGI(TAG, "Last rx_len:    %u", s_rx_len);
            ESP_LOGI(TAG, "==================");
            last_report_ms = now_ms;
        }
    }
}

/* ── Public: Initialise the I²C slave ────────────── */
esp_err_t i2c_slave_b_init(void)
{
    /* ── Create RX queue for ISR → task communication ─ */
    s_rx_queue = xQueueCreate(8, sizeof(uint8_t));
    if (s_rx_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create RX queue");
        return ESP_ERR_NO_MEM;
    }

    /* ── Initialise Wire in slave mode ────────────────
     * Wire.begin(uint8_t slaveAddr, int sda, int scl, uint32_t freq)
     * Configures the hardware I²C peripheral (I2C_NUM_0) as a slave.
     */
    bool ok = Wire.begin(SW_I2C_SLAVE_ADDR, SW_I2C_SDA, SW_I2C_SCL, SW_I2C_FREQ);
    if (!ok) {
        ESP_LOGE(TAG, "Wire.begin(%d, %d, %d, %lu) failed",
                 SW_I2C_SLAVE_ADDR, SW_I2C_SDA, SW_I2C_SCL, SW_I2C_FREQ);
        vQueueDelete(s_rx_queue);
        s_rx_queue = NULL;
        return ESP_FAIL;
    }

    /* Register I²C event callbacks */
    Wire.onReceive(onReceive);
    Wire.onRequest(onRequest);

    /* ── Launch processing task ────────────────────── */
    BaseType_t ret = xTaskCreate(i2c_slave_task, "i2c_slave",
                                  4096, NULL, 4, NULL);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create slave task");
        vQueueDelete(s_rx_queue);
        s_rx_queue = NULL;
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "I²C slave ready at 0x%02X on IO%d(SDA)/IO%d(SCL) [Arduino Wire]",
             SW_I2C_SLAVE_ADDR, SW_I2C_SDA, SW_I2C_SCL);
    return ESP_OK;
}