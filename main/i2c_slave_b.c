/*
 * i2c_slave_b.c — Board B Software I²C Slave Implementation
 *
 * Listens at 0x09 on the software I²C bus (IO16=SDA, IO17=SCL).
 * Receives motor commands from Board A (master).
 *
 * Uses GPIO interrupts to implement a bit-banged software I²C slave
 * so that both hardware I²C ports (I2C_NUM_0, I2C_NUM_1) remain free
 * for the AS5600 magnetic encoders:
 *   - I2C_NUM_0: Sensor 1 (Motor 0) on IO18/IO19
 *   - I2C_NUM_1: Sensor 2 (Motor 1) on IO5/IO23
 *
 * The software I²C slave on IO16/IO17 is completely independent of
 * the hardware I²C sensor buses.
 */

#include "i2c_slave_b.h"
#include "i2c_protocol.h"
#include "pin_config_b.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "rom/ets_sys.h"
#include <string.h>

static const char *TAG = "I2C_SLAVE_B";

/* ── Software I²C Slave State Machine ─────────────── */
typedef enum {
    STATE_IDLE,
    STATE_START,
    STATE_ADDRESS,
    STATE_RX_DATA,
    STATE_ACK,
    STATE_STOP,
} i2c_slave_state_t;

/* Hardware parameters */
#define SW_I2C_SDA            PIN_SW_I2C_SDA      /* IO16 */
#define SW_I2C_SCL            PIN_SW_I2C_SCL      /* IO17 */
#define SW_I2C_SLAVE_ADDR     I2C_ADDR_MOTOR      /* 0x09 */

/* Timing (for standard-mode ~100 kHz) */
#define SW_I2C_HALF_PERIOD_US 5   /* 100 kHz → 5 µs half-cycle */
#define SW_I2C_TIMEOUT_US     50  /* SCL stuck-low watchdog */

/* Receive buffer */
#define SW_I2C_RX_BUF_LEN     128
static uint8_t s_rx_buf[SW_I2C_RX_BUF_LEN];
static volatile uint8_t s_rx_len;
static volatile uint8_t s_rx_bit_count;
static volatile uint8_t s_rx_shift_reg;
static volatile uint8_t s_rx_addr_byte;
static volatile bool    s_addr_match;
static volatile bool    s_is_read_op;  /* master read-after-write flag */
static volatile i2c_slave_state_t s_state = STATE_IDLE;

/* Queue to wake the processing task */
static QueueHandle_t s_rx_queue;

/* ── Forward declarations ─────────────────────────── */
static void i2c_slave_isr_handler(void *arg);
static void i2c_slave_task(void *pvParameters);

/* ── GPIO helpers (inline for speed in ISR) ────────── */
static inline int sda_read(void) {
    return gpio_get_level(SW_I2C_SDA);
}
static inline int scl_read(void) {
    return gpio_get_level(SW_I2C_SCL);
}
static inline void sda_write(int level) {
    gpio_set_level(SW_I2C_SDA, level);
}

/* ── Microsecond delay (ISR-safe via ets_delay_us) ── */
static void sw_delay_us(uint32_t us) {
    ets_delay_us(us);
}

/* ── Command handler table ────────────────────────── */
typedef struct {
    uint8_t cmd;
    uint8_t expected_len;  /* total bytes including command */
} cmd_info_t;

static const cmd_info_t s_cmd_table[] = {
    {CMD_SET_MOTOR_ANGLE,   3},
    {CMD_READ_MOTOR_ANGLE,  1},
    {CMD_SET_MOTOR_MODE,    2},
    {CMD_SET_MOTOR_TORQUE,  2},
    {CMD_SET_MOTOR_DETENTS, 2},
    {CMD_READ_BOTH_ANGLES,  1},
};

static void handle_command(const uint8_t *data, size_t len) {
    if (len < 1) return;

    uint8_t cmd = data[0];

    /* Heartbeat/ping response */
    if (cmd == 0xFF) {
        return;
    }
    for (size_t i = 0; i < sizeof(s_cmd_table) / sizeof(s_cmd_table[0]); i++) {
        if (s_cmd_table[i].cmd == cmd) {
            if (len < s_cmd_table[i].expected_len) return;
            switch (cmd) {
            case CMD_SET_MOTOR_ANGLE:
                ESP_LOGI(TAG, "CMD_SET_MOTOR_ANGLE motor=%d angle=%d",
                         data[1], (data[2] << 8) | data[3] ? 0 : 0);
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

/* ── ISR: GPIO edge interrupt for SCL and SDA ──────── */
static void IRAM_ATTR i2c_slave_isr_handler(void *arg) {
    (void)arg;
    int scl = scl_read();
    int sda = sda_read();

    /* ── START condition: SDA ↓ while SCL = 1 ──────── */
    if (s_state == STATE_IDLE && scl == 1 && sda == 0) {
        s_state = STATE_START;
        s_rx_bit_count = 0;
        s_rx_len = 0;
        s_rx_shift_reg = 0;
        s_addr_match = false;
        s_is_read_op = false;
        return;
    }

    /* ── STOP condition: SDA ↑ while SCL = 1 ────────── */
    if (scl == 1 && sda == 1) {
        if (s_state != STATE_IDLE && s_addr_match && s_rx_len > 0) {
            /* Dispatch received command to processing task */
            BaseType_t xHigherPriorityTaskWoken = pdFALSE;
            xQueueSendFromISR(s_rx_queue, &s_rx_len, &xHigherPriorityTaskWoken);
            if (xHigherPriorityTaskWoken == pdTRUE) {
                portYIELD_FROM_ISR();
            }
        }
        s_state = STATE_IDLE;
        s_addr_match = false;
        sda_write(1);
        return;
    }

    /* ── SCL rising edge: sample SDA ────────────────── */
    if (scl == 1) {
        switch (s_state) {
        case STATE_START:
            /* First clock after start — begin address byte */
            s_state = STATE_ADDRESS;
            s_rx_bit_count = 0;
            s_rx_shift_reg = 0;
            break;

        case STATE_ADDRESS:
        case STATE_RX_DATA:
            /* Shift in the bit (MSB first) */
            s_rx_shift_reg = (uint8_t)((s_rx_shift_reg << 1) | (sda ? 1 : 0));
            s_rx_bit_count++;
            if (s_rx_bit_count >= 8) {
                if (s_state == STATE_ADDRESS) {
                    /* Address byte received; check if it's for us */
                    uint8_t addr = (uint8_t)(s_rx_shift_reg >> 1);
                    s_is_read_op = (s_rx_shift_reg & 0x01) ? true : false;
                    s_addr_match = (addr == SW_I2C_SLAVE_ADDR);
                    s_rx_addr_byte = s_rx_shift_reg;
                } else {
                    /* Data byte received */
                    if (s_addr_match && s_rx_len < SW_I2C_RX_BUF_LEN) {
                        s_rx_buf[s_rx_len] = s_rx_shift_reg;
                        s_rx_len++;
                    }
                }
                s_state = STATE_ACK;
            }
            break;

        default:
            break;
        }
    }
    /* ── SCL falling edge ───────────────────────────── */
    else {
        switch (s_state) {
        case STATE_ACK:
            /* Drive ACK (SDA low) if address matched */
            if (s_addr_match) {
                sda_write(0);
            } else {
                sda_write(1);
            }
            s_state = (s_state == STATE_ACK && s_rx_bit_count >= 8 &&
                       s_rx_addr_byte != 0)
                          ? STATE_RX_DATA
                          : STATE_IDLE;
            /* Reset for next byte */
            s_rx_bit_count = 0;
            s_rx_shift_reg = 0;
            /* If this was the address byte and matched, next byte is data */
            if (s_addr_match) {
                s_state = STATE_RX_DATA;
            }
            break;

        case STATE_RX_DATA:
            /* Release SDA for next bit */
            sda_write(1);
            break;

        default:
            /* Release SDA */
            sda_write(1);
            break;
        }
    }
}

/* ── Processing task ───────────────────────────────── */
static void i2c_slave_task(void *pvParameters) {
    (void)pvParameters;
    ESP_LOGI(TAG, "Software I²C slave task started");

    uint8_t len;
    for (;;) {
        if (xQueueReceive(s_rx_queue, &len, portMAX_DELAY) == pdTRUE) {
            if (len > 0 && len <= SW_I2C_RX_BUF_LEN) {
                handle_command(s_rx_buf, len);
            }
        }
    }
}

/* ── Public: Initialise the software I²C slave ──────── */
esp_err_t i2c_slave_b_init(void) {
    /* ── GPIO configuration ───────────────────────────
     * SDA: open-drain with pull-up, input + output
     * SCL: input only (master drives clock)
     */
    gpio_config_t sda_conf = {
        .pin_bit_mask = (1ULL << SW_I2C_SDA),
        .mode         = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_ANYEDGE,
    };
    gpio_config_t scl_conf = {
        .pin_bit_mask = (1ULL << SW_I2C_SCL),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_ANYEDGE,
    };

    esp_err_t err = gpio_config(&sda_conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SDA GPIO config failed: %s", esp_err_to_name(err));
        return err;
    }
    err = gpio_config(&scl_conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SCL GPIO config failed: %s", esp_err_to_name(err));
        return err;
    }

    /* Release SDA (idle high) */
    sda_write(1);

    /* Create RX queue for ISR → task communication */
    s_rx_queue = xQueueCreate(8, sizeof(uint8_t));
    if (s_rx_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create RX queue");
        return ESP_ERR_NO_MEM;
    }

    /* Install GPIO ISR */
    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "gpio_install_isr_service failed: %s", esp_err_to_name(err));
        return err;
    }

    err = gpio_isr_handler_add(SW_I2C_SDA, i2c_slave_isr_handler, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SDA ISR handler add failed: %s", esp_err_to_name(err));
        return err;
    }
    err = gpio_isr_handler_add(SW_I2C_SCL, i2c_slave_isr_handler, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SCL ISR handler add failed: %s", esp_err_to_name(err));
        return err;
    }

    /* Launch processing task */
    BaseType_t ret = xTaskCreate(i2c_slave_task, "sw_i2c_slave",
                                  4096, NULL, 4, NULL);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create slave task");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "Software I²C slave ready at 0x%02X on IO%d(SDA)/IO%d(SCL)",
             SW_I2C_SLAVE_ADDR, SW_I2C_SDA, SW_I2C_SCL);
    return ESP_OK;
}