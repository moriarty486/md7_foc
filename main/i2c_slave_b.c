/*
 * i2c_slave_b.c — Board B Software I²C Slave
 *
 * Arduino-style API:  i2c_slave_begin(SLAVE_ADDR, SDA_PIN, SCL_PIN, FREQ)
 *
 * Bit‑banged I²C slave via GPIO interrupts.  Both ESP32 hardware I²C
 * controllers remain free for the AS5600 magnetic encoders:
 *   - I2C_NUM_0: Motor 0 encoder (IO18/IO19)
 *   - I2C_NUM_1: Motor 1 encoder (IO5/IO23)
 * The software slave listens on IO16 (SDA) and IO17 (SCL).
 *
 * State machine:
 *   IDLE → START → ADDR(bits 0‑7) → ACK(drive ACK on 9th SCL↓)
 *        → DATA(bits 0‑7) → ACK → DATA → … → STOP → deliver → IDLE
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
#include <string.h>

static const char *TAG = "I2C_SLAVE";

/* ── Instance ────────────────────────────────────────────────────── */
typedef struct {
    int      sda_pin;
    int      scl_pin;
    uint8_t  address;
    uint32_t frequency;
    bool     running;
} i2c_slave_instance_t;

static i2c_slave_instance_t s_inst;

/* ── RX buffer ────────────────────────────────────────────────────── */
#define SW_I2C_RX_BUF_LEN  256
static uint8_t  s_rx_buf[SW_I2C_RX_BUF_LEN];
static volatile uint8_t  s_bit_count;    /* 0‑7 while receiving, 8=ACK phase */
static volatile uint8_t  s_shift_reg;    /* current byte being assembled */
static volatile uint16_t s_rx_len;       /* total bytes stored in frame */
static volatile bool     s_addr_match;   /* true = slave was addressed */
static volatile bool     s_is_addr_byte; /* true = receiving address, false = data */

/* ── State machine ────────────────────────────────────────────────── */
typedef enum {
    STATE_IDLE,
    STATE_START,
    STATE_ADDR,    /* receiving address byte */
    STATE_DATA,    /* receiving data byte */
    STATE_ACK,     /* driving ACK/NACK */
} i2c_slave_state_t;

static volatile i2c_slave_state_t s_state = STATE_IDLE;

/* ── Saved pin levels ────────────────────────────────────────────── */
static volatile int s_prev_sda = 1;
static volatile int s_prev_scl = 1;

/* ── Debug counters ───────────────────────────────────────────────── */
static volatile uint32_t s_dbg_isr;
static volatile uint32_t s_dbg_start;
static volatile uint32_t s_dbg_addr;
static volatile uint32_t s_dbg_match;
static volatile uint32_t s_dbg_mismatch;
static volatile uint32_t s_dbg_bytes;
static volatile uint32_t s_dbg_stop;
static volatile uint32_t s_dbg_q_ok;
static volatile uint32_t s_dbg_q_full;

/* ── Queue ────────────────────────────────────────────────────────── */
static QueueHandle_t s_rx_queue;

/* ── Helpers ──────────────────────────────────────────────────────── */
static inline int sda_read(void)    { return gpio_get_level(s_inst.sda_pin); }
static inline int scl_read(void)    { return gpio_get_level(s_inst.scl_pin); }
static inline void sda_drive(int l) { gpio_set_level(s_inst.sda_pin, l); }

/* ── Command table ────────────────────────────────────────────────── */
typedef struct {
    uint8_t cmd;
    uint8_t expected_len;
} cmd_info_t;

static const cmd_info_t s_cmd_table[] = {
    {CMD_SET_MOTOR_ANGLE,   4},
    {CMD_READ_MOTOR_ANGLE,  2},
    {CMD_SET_MOTOR_MODE,    3},
    {CMD_SET_MOTOR_TORQUE,  3},
    {CMD_SET_MOTOR_DETENTS, 3},
    {CMD_READ_BOTH_ANGLES,  1},
    {CMD_OCTAVE_SHIFT,      2},
};

static void dispatch_command(const uint8_t *data, size_t len) {
    if (len < 1) return;
    uint8_t cmd = data[0];

    if (cmd == CMD_PING) {
        ESP_LOGI(TAG, "<<< HEARTBEAT >>>");
        return;
    }
    for (size_t i = 0; i < sizeof(s_cmd_table) / sizeof(s_cmd_table[0]); i++) {
        if (s_cmd_table[i].cmd != cmd) continue;
        if (len < s_cmd_table[i].expected_len) {
            ESP_LOGW(TAG, "Short pkt cmd=0x%02X got=%u need=%u",
                     cmd, (unsigned)len, s_cmd_table[i].expected_len);
            return;
        }
        switch (cmd) {
        case CMD_SET_MOTOR_ANGLE:
            ESP_LOGI(TAG, "SET_ANGLE motor=%u angle=%u",
                     data[1], ((uint16_t)data[2] << 8) | data[3]);
            break;
        case CMD_READ_MOTOR_ANGLE:
            ESP_LOGI(TAG, "READ_ANGLE motor=%u", data[1]);
            break;
        case CMD_SET_MOTOR_MODE:
            ESP_LOGI(TAG, "SET_MODE motor=%u mode=%u", data[1], data[2]);
            break;
        case CMD_SET_MOTOR_TORQUE:
            ESP_LOGI(TAG, "SET_TORQUE motor=%u torque=%u", data[1], data[2]);
            break;
        case CMD_SET_MOTOR_DETENTS:
            ESP_LOGI(TAG, "SET_DETENTS motor=%u detents=%u", data[1], data[2]);
            break;
        case CMD_READ_BOTH_ANGLES:
            ESP_LOGI(TAG, "READ_BOTH_ANGLES");
            break;
        }
        return;
    }
    ESP_LOGW(TAG, "Unknown cmd 0x%02X", cmd);
}

/* ── GPIO ISR ──────────────────────────────────────────────────────
 *
 * Registered on ANYEDGE for both SDA and SCL.
 *
 * I²C slave timing for one byte (see I²C spec, §3):
 *   SCL ↑: sample SDA → shift into rx register
 *   SCL ↓: release SDA (master changes data in next half‑cycle)
 *   After 8 data bits → enter STATE_ACK on 9th SCL↑
 *     • 1st SCL↓ in STATE_ACK: drive ACK value on SDA
 *     • 2nd SCL↓ in STATE_ACK: release SDA, advance to DATA/IDLE
 *
 * s_ack_scld_count disambiguates the two consecutive falling edges.
 */

static volatile uint8_t s_ack_scld_count;

static volatile i2c_slave_state_t s_last_state = STATE_IDLE;  /* for debug */
static volatile uint32_t s_dbg_stuck;  /* STUCK transitions */

static void IRAM_ATTR isr_handler(void *arg) {
    (void)arg;

    int scl = scl_read();
    int sda = sda_read();
    int prev_sda = s_prev_sda;
    int prev_scl = s_prev_scl;

    s_prev_sda = sda;
    s_prev_scl = scl;
    s_dbg_isr++;

    /* Track state changes for debug */
    if (s_state != s_last_state) {
        s_last_state = s_state;
    }

    /* ── START: SDA 1→0 while SCL=1 (and SCL was actually 1) ── */
    if (prev_sda == 1 && sda == 0 && scl == 1) {
        /* Guard: don't treat the 1st SCL↑ data bit as a new START.
         * A genuine START has SCL high for >= half a bit period.
         * The false START pattern is: prev_sda=1 (we released SDA
         * on SCL↓), sda=0 (master holds SDA low for bit=0 on the
         * very next SCL↑).  We detect this because s_state is
         * already in ADDR/DATA, not IDLE.  Skip reset. */
        if (s_state != STATE_IDLE) {
            /* This is a data bit, not a real START. */
            return;
        }
        s_state         = STATE_START;
        s_last_state    = STATE_START;
        s_bit_count     = 0;
        s_shift_reg     = 0;
        s_rx_len        = 0;
        s_addr_match    = false;
        s_is_addr_byte  = true;
        s_ack_scld_count = 0;
        s_dbg_start++;
        return;
    }

    /* ── STOP: SDA 0→1 while SCL=1 ───────────────────────────── */
    if (prev_sda == 0 && sda == 1 && scl == 1
        && s_state != STATE_IDLE) {
        s_dbg_stop++;
        if (s_addr_match && s_rx_len > 0) {
            uint16_t len = s_rx_len;
            BaseType_t woke = pdFALSE;
            if (xQueueSendFromISR(s_rx_queue, &len, &woke) == pdTRUE)
                s_dbg_q_ok++;
            else
                s_dbg_q_full++;
            if (woke) portYIELD_FROM_ISR();
        }
        s_state      = STATE_IDLE;
        s_last_state = STATE_IDLE;
        s_addr_match = false;
        sda_drive(1);
        /* Re‑read actual SDA so prev_sda matches reality */
        s_prev_sda = sda_read();
        return;
    }

    /* ── SCL ↑ (0→1): sample SDA ─────────────────────────────── */
    if (prev_scl == 0 && scl == 1) {
        if (s_state == STATE_START) {
            s_state = STATE_ADDR;
            s_last_state = STATE_ADDR;
            s_is_addr_byte = true;
            s_bit_count = 0;
            s_shift_reg = 0;
            s_ack_scld_count = 0;
        }

        if (s_state == STATE_ADDR || s_state == STATE_DATA) {
            /* Shift in a data bit */
            s_shift_reg = (uint8_t)((s_shift_reg << 1) | (sda ? 1 : 0));
            s_bit_count++;

            /* 8 bits complete → enter ACK phase */
            if (s_bit_count >= 8) {
                if (s_is_addr_byte) {
                    s_dbg_addr++;
                    uint8_t addr7 = (uint8_t)(s_shift_reg >> 1);
                    s_addr_match = (addr7 == s_inst.address);
                    if (s_addr_match) s_dbg_match++;
                    else              s_dbg_mismatch++;
                }
                s_state = STATE_ACK;
                s_last_state = STATE_ACK;
                s_ack_scld_count = 0;
            }
        }
        /* STATE_ACK: master samples our driven ACK — no action */
        return;
    }

    /* ── SCL ↓ (1→0): release SDA / drive ACK ────────────────── */
    if (prev_scl == 1 && scl == 0) {
        switch (s_state) {

        case STATE_START:
            sda_drive(1);
            s_prev_sda = sda_read();  /* sync */
            break;

        case STATE_ADDR:
        case STATE_DATA:
            sda_drive(1);
            s_prev_sda = sda_read();  /* sync */
            break;

        case STATE_ACK:
            s_ack_scld_count++;
            if (s_ack_scld_count == 1) {
                if (s_addr_match) {
                    sda_drive(0);
                    s_prev_sda = sda_read();  /* sync */
                } else {
                    sda_drive(1);
                    s_prev_sda = sda_read();  /* sync */
                }
            } else {
                /* Second SCL↓: release SDA, advance state */
                sda_drive(1);
                s_prev_sda = sda_read();  /* sync */
                s_ack_scld_count = 0;

                if (s_addr_match) {
                    if (!s_is_addr_byte) {
                        if (s_rx_len < SW_I2C_RX_BUF_LEN) {
                            s_rx_buf[s_rx_len] = s_shift_reg;
                            s_rx_len++;
                            s_dbg_bytes++;
                        }
                    }
                    s_is_addr_byte = false;
                    s_state = STATE_DATA;
                    s_last_state = STATE_DATA;
                } else {
                    s_state = STATE_IDLE;
                    s_last_state = STATE_IDLE;
                }
                s_bit_count = 0;
                s_shift_reg = 0;
            }
            break;

        default:
            sda_drive(1);
            s_prev_sda = sda_read();
            break;
        }
        return;
    }

    /* ── Catch truly spurious ISRs (both pins unchanged) ─────── */
    if (prev_scl == scl && prev_sda == sda) {
        s_dbg_stuck++;
        return;
    }
    /* Other single‑pin transitions (e.g., SDA with SCL stable
     * during inter‑bit gaps) are normal — don't count as stuck. */
}

/* ── Command processing task ─────────────────────────────────────── */
static void i2c_slave_task(void *pvParameters) {
    (void)pvParameters;
    ESP_LOGI(TAG, "Slave task started, addr=0x%02X", s_inst.address);

    uint32_t last_log_ms = 0;
    for (;;) {
        uint16_t len;
        if (xQueueReceive(s_rx_queue, &len, pdMS_TO_TICKS(2000)) == pdTRUE) {
            if (len > 0 && len <= SW_I2C_RX_BUF_LEN) {
                ESP_LOGI(TAG, "RX %u bytes: [%02X %02X …]",
                         len, s_rx_buf[0], len > 1 ? s_rx_buf[1] : 0);
                dispatch_command(s_rx_buf, len);
            }
        }

        uint32_t now = esp_timer_get_time() / 1000;
        if ((now - last_log_ms) > 3000) {
            static const char *state_names[] = {"IDLE","START","ADDR","DATA","ACK"};
            ESP_LOGI(TAG,
                "ISR=%lu S=%s ST=%lu AD=%lu(m=%lu/mm=%lu) "
                "BY=%lu SP=%lu STK=%lu Q=%lu(f=%lu)",
                s_dbg_isr,
                state_names[s_last_state],
                s_dbg_start, s_dbg_addr, s_dbg_match, s_dbg_mismatch,
                s_dbg_bytes, s_dbg_stop, s_dbg_stuck,
                s_dbg_q_ok, s_dbg_q_full);
            last_log_ms = now;
        }
    }
}

/* ── Public API ──────────────────────────────────────────────────── */

esp_err_t i2c_slave_begin(uint8_t address, int sda_pin, int scl_pin,
                           uint32_t freq) {
    if (s_inst.running)
        return ESP_ERR_INVALID_STATE;

    s_inst.sda_pin   = sda_pin;
    s_inst.scl_pin   = scl_pin;
    s_inst.address   = address & 0x7F;
    s_inst.frequency = freq;

    /* SDA: open‑drain, pull‑up, any‑edge interrupt */
    gpio_config_t sda_conf = {
        .pin_bit_mask = (1ULL << sda_pin),
        .mode         = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_ANYEDGE,
    };
    gpio_config_t scl_conf = {
        .pin_bit_mask = (1ULL << scl_pin),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_ANYEDGE,
    };

    esp_err_t err = gpio_config(&sda_conf);
    if (err != ESP_OK) { ESP_LOGE(TAG, "SDA cfg fail"); return err; }
    err = gpio_config(&scl_conf);
    if (err != ESP_OK) { ESP_LOGE(TAG, "SCL cfg fail"); return err; }

    sda_drive(1);

    s_rx_queue = xQueueCreate(8, sizeof(uint16_t));
    if (!s_rx_queue) {
        ESP_LOGE(TAG, "Queue create fail");
        return ESP_ERR_NO_MEM;
    }

    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
        return err;

    err = gpio_isr_handler_add(sda_pin, isr_handler, NULL);
    if (err != ESP_OK) return err;
    err = gpio_isr_handler_add(scl_pin, isr_handler, NULL);
    if (err != ESP_OK) return err;

    if (xTaskCreate(i2c_slave_task, "i2c_slave", 4096, NULL, 4, NULL)
        != pdPASS) {
        ESP_LOGE(TAG, "Task create fail");
        return ESP_ERR_NO_MEM;
    }

    s_inst.running = true;
    ESP_LOGI(TAG, "Ready addr=0x%02X sda=IO%d scl=IO%d freq=%lu Hz",
             s_inst.address, sda_pin, scl_pin, freq);
    return ESP_OK;
}

esp_err_t i2c_slave_b_init(void) {
    return i2c_slave_begin(I2C_ADDR_MOTOR,
                           PIN_SW_I2C_SDA,
                           PIN_SW_I2C_SCL,
                           100000);
}