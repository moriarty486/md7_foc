/*
 * Dual BLDC Motor FOC Control with AS5600 Sensors
 *
 * Motor 0 — Haptic knob (torque mode) with sinusoidal detents for
 *           octave switching.  Sends CMD_OCTAVE_SHIFT to Board A via UART.
 * Motor 1 — DJ mixer‑style disc (velocity mode).
 *
 * I²C sensor topology:
 *   - HW I2C_NUM_0 (IO18=SCL, IO19=SDA): Sensor 1 (AS5600 Motor 0, addr 0x36)
 *   - HW I2C_NUM_1 (IO5=SCL,  IO23=SDA): Sensor 2 (AS5600 Motor 1, addr 0x36)
 *
 * Inter-board communication:
 *   - UART1 (RX=GPIO16 ← Board A TX/GPIO3, TX=GPIO4 → Board A RX/GPIO46)
 *   - Receives framed motor commands from Board A at 115200 baud
 *   - Sends unsolicited CMD_OCTAVE_SHIFT notifications when knob detent changes
 */

#include "esp_log.h"
#include "esp_simplefoc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "uart_comm_b.h"
#include "i2c_protocol.h"
#include <math.h>
#include <stdio.h>

static const char *TAG = "FOC";

/* ─────────────────────────────────────────────────────────────────
 *  Haptic knob parameters (Motor 0)
 * ───────────────────────────────────────────────────────────────── */
#define KNOB_NUM_DETENTS        5       /* octaves: -2, -1,  0, +1, +2 */
#define KNOB_DETENT_STRENGTH    2.5f    /* N·m/rad — spring stiffness   */
#define KNOB_DAMPING            0.08f   /* velocity damping coefficient  */
#define KNOB_DEBOUNCE_MS        80      /* settle time before octave change */
#define KNOB_RESEND_MS          200     /* periodic re-send interval      */

/* Octave value for each detent position (index 0 → octave -2, etc.) */
static const int8_t s_octave_map[KNOB_NUM_DETENTS] = { -1, 0, 1, 2, 3 };

/* ── Knob state ────────────────────────────────────────────────── */
static int      s_cur_detent      = 1;       /* start at octave 0 (index 1) */
static int8_t   s_last_octave     = 0;       /* last octave sent to Board A */
static bool     s_detent_stable   = false;   /* true = settled in detent     */
static uint32_t s_stable_since_ms = 0;       /* timestamp of last detent match */
static uint32_t s_last_send_ms    = 0;       /* timestamp of last UART send   */

/* ── Sensor 1 — AS5600 on I2C_NUM_0 (SCL=IO18, SDA=IO19) ────────── */
static AS5600 sensor1(I2C_NUM_0, GPIO_NUM_18, GPIO_NUM_19);

/* ── Sensor 2 — AS5600 on I2C_NUM_1 (SCL=IO5, SDA=IO23) ─────────── */
static AS5600 sensor2(I2C_NUM_1, GPIO_NUM_5, GPIO_NUM_23);

/* ── Motor 0 — Haptic knob (torque mode) ─────────────────────────── */
static BLDCMotor motor0(6);                    /* pole-pair count */
static BLDCDriver3PWM driver0(32, 33, 25);     /* phA, phB, phC — MCPWM group 0 */

/* ── Motor 1 — DJ mixer disc (velocity mode) ─────────────────────── */
static BLDCMotor motor1(6);                    /* pole-pair count */
static BLDCDriver3PWM driver1(26, 27, 14);     /* phA, phB, phC — MCPWM group 1 */

/* ─────────────────────────────────────────────────────────────────
 *  Helper: find nearest detent index for a given mechanical angle.
 *  Returns index into s_octave_map[].
 * ───────────────────────────────────────────────────────────────── */
static int find_nearest_detent(float angle_rad)
{
    /* Normalise to [0, 2π) */
    float a = fmodf(angle_rad, 2.0f * (float)M_PI);
    if (a < 0.0f) a += 2.0f * (float)M_PI;

    float spacing = (2.0f * (float)M_PI) / (float)KNOB_NUM_DETENTS;
    int idx = (int)roundf(a / spacing);

    /* Wrap into valid range */
    while (idx >= KNOB_NUM_DETENTS) idx -= KNOB_NUM_DETENTS;
    while (idx < 0)                idx += KNOB_NUM_DETENTS;

    return idx;
}

/* ─────────────────────────────────────────────────────────────────
 *  Motor 0 task — Haptic knob with sinusoidal detent spring force.
 *  Detects stable detent changes and sends CMD_OCTAVE_SHIFT to
 *  Board A via UART.
 * ───────────────────────────────────────────────────────────────── */
static void motor0_knob_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Motor 0 haptic knob task started");

    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1);   /* 1 kHz loop */

    for (;;) {
        /* ── FOC current sensing ───────────────────────── */
        motor0.loopFOC();

        /* ── Read mechanical angle & velocity ──────────── */
        float angle    = motor0.shaft_angle;      /* rad, 0…2π per rev */
        float velocity = motor0.shaft_velocity;   /* rad/s */

        /* ── Find nearest detent ───────────────────────── */
        int    det_idx   = find_nearest_detent(angle);
        float  spacing   = (2.0f * (float)M_PI) / (float)KNOB_NUM_DETENTS;
        float  det_angle = (float)det_idx * spacing;
        /* ── Normalise angle for error calc ─────────────── */
        float a = fmodf(angle, 2.0f * (float)M_PI);
        if (a < 0.0f) a += 2.0f * (float)M_PI;
        /* ── Angular error (shortest path, ±π) ─────────── */
        float error = a - det_angle;
        if (error > (float)M_PI)       error -= 2.0f * (float)M_PI;
        else if (error < -(float)M_PI) error += 2.0f * (float)M_PI;

        /* ── Sinusoidal spring torque + velocity damping ──
         *   τ = –K·sin(θ_err) – D·ω
         *   sin() profile creates natural "clicky" haptic detents.
         * ──────────────────────────────────────────────── */
        float torque = -KNOB_DETENT_STRENGTH * sinf(error)
                       - KNOB_DAMPING * velocity;

        motor0.target = torque;
        motor0.move();

        /* ── Octave‑change detection with debounce ──────── */
        if (det_idx == s_cur_detent) {
            /* Staying on same detent — check for stability timeout */
            uint32_t now_ms = esp_timer_get_time() / 1000;
            if (!s_detent_stable) {
                if ((now_ms - s_stable_since_ms) >= KNOB_DEBOUNCE_MS) {
                    s_detent_stable = true;
                    s_last_send_ms  = now_ms;
                    int8_t new_oct = s_octave_map[det_idx];
                    if (new_oct != s_last_octave) {
                        s_last_octave = new_oct;
                        uint8_t payload = (uint8_t)(new_oct);
                        uart_comm_b_send_command(CMD_OCTAVE_SHIFT,
                                                 &payload, 1);
                        ESP_LOGI(TAG, "→ Octave %d (sent CMD_OCTAVE_SHIFT to Board A)",
                                 new_oct);
                    }
                }
            } else {
                /* Detent is stable — periodically re-send to ensure
                 * Board A never misses an octave shift. */
                if ((now_ms - s_last_send_ms) >= KNOB_RESEND_MS) {
                    s_last_send_ms = now_ms;
                    uint8_t payload = (uint8_t)(s_last_octave);
                    uart_comm_b_send_command(CMD_OCTAVE_SHIFT,
                                             &payload, 1);
                }
            }
        } else {
            /* Knob moved to a new detent — reset debounce timer */
            s_cur_detent      = det_idx;
            s_detent_stable   = false;
            s_stable_since_ms = esp_timer_get_time() / 1000;
        }

        vTaskDelayUntil(&last_wake, period);
    }
}

/* ─────────────────────────────────────────────────────────────────
 *  Motor 1 task — DJ mixer‑style disc (velocity control)
 * ───────────────────────────────────────────────────────────────── */
static void motor1_disc_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Motor 1 DJ disc task started");
    for (;;) {
        motor1.loopFOC();
        motor1.move();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

/* ─────────────────────────────────────────────────────────────────
 *  app_main
 * ───────────────────────────────────────────────────────────────── */
extern "C" void app_main(void)
{
    /* ── Debug output ────────────────────────────────────── */
    SimpleFOCDebug::enable();
    Serial.begin(115200);

    ESP_LOGI(TAG, "=== Dual BLDC FOC — esp_simplefoc ===");
    ESP_LOGI(TAG, "Motor 0: haptic knob (octave switch)");
    ESP_LOGI(TAG, "Motor 1: DJ mixer disc (velocity)");

    /* ─────────────────────────────────────────────────────
     *  UART — inter‑board command link
     *  RX=GPIO16 ← Board A TX (GPIO3)
     *  TX=GPIO4  → Board A RX (GPIO46)
     * ───────────────────────────────────────────────────── */
    uart_comm_b_init(115200);

    /* ─────────────────────────────────────────────────────
     *  Sensor 1 — AS5600 on I2C_NUM_0 (IO18=SCL, IO19=SDA)
     * ───────────────────────────────────────────────────── */
    sensor1.init();
    ESP_LOGI(TAG, "Sensor 1 (Motor 0 knob) initialized on I2C_NUM_0");

    /* ─────────────────────────────────────────────────────
     *  Sensor 2 — AS5600 on I2C_NUM_1 (IO5=SCL, IO23=SDA)
     * ───────────────────────────────────────────────────── */
    sensor2.init();
    ESP_LOGI(TAG, "Sensor 2 (Motor 1 disc) initialized on I2C_NUM_1");

    /* ─────────────────────────────────────────────────────
     *  Driver 0 — MCPWM group 0 (pins 32, 33, 25)
     * ───────────────────────────────────────────────────── */
    driver0.voltage_power_supply = 12;
    driver0.voltage_limit = 11;
    driver0.init(0);

    /* ─────────────────────────────────────────────────────
     *  Driver 1 — MCPWM group 1 (pins 26, 27, 14)
     * ───────────────────────────────────────────────────── */
    driver1.voltage_power_supply = 12;
    driver1.voltage_limit = 11;
    driver1.init(1);

    /* ─────────────────────────────────────────────────────
     *  Motor 0 — Haptic knob (torque control)
     *  Spring‑loaded detents give tactile "clicks" when
     *  the user rotates between octave positions.
     * ───────────────────────────────────────────────────── */
    motor0.linkSensor(&sensor1);
    motor0.linkDriver(&driver0);
    motor0.foc_modulation = FOCModulationType::SpaceVectorPWM;
    motor0.controller = MotionControlType::torque;
    motor0.torque_controller = TorqueControlType::voltage;
    motor0.voltage_limit = 11;
    motor0.voltage_sensor_align = 2;

    motor0.init();
    motor0.initFOC();
    ESP_LOGI(TAG, "Motor 0 (haptic knob) ready — %d detents", KNOB_NUM_DETENTS);

    /* ─────────────────────────────────────────────────────
     *  Motor 1 — DJ mixer disc (velocity control)
     * ───────────────────────────────────────────────────── */
    motor1.linkSensor(&sensor2);
    motor1.linkDriver(&driver1);
    motor1.foc_modulation = FOCModulationType::SpaceVectorPWM;
    motor1.controller = MotionControlType::velocity;

    motor1.PID_velocity.P = 0.02f;
    motor1.PID_velocity.I = 4.0f;
    motor1.voltage_limit = 11;
    motor1.voltage_sensor_align = 2;
    motor1.LPF_velocity.Tf = 0.00f;

    motor1.useMonitoring(Serial);
    motor1.init();
    motor1.initFOC();
    motor1.target = 5;
    ESP_LOGI(TAG, "Motor 1 (DJ disc) ready");

    /* ─────────────────────────────────────────────────────
     *  Commander — serial command interface
     *    A → motor 0 (knob),  B → motor 1 (disc)
     * ───────────────────────────────────────────────────── */
    static Commander command = Commander(Serial);

    command.add(
        'A', [](char *c) { command.motor(&motor0, c); }, (char *)"motor 0 knob");
    command.add(
        'B', [](char *c) { command.motor(&motor1, c); }, (char *)"motor 1 disc");

    ESP_LOGI(TAG, "Starting FOC tasks...");

    xTaskCreatePinnedToCore(motor0_knob_task, "motor0_knob",
                            4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(motor1_disc_task, "motor1_disc",
                            4096, NULL, 5, NULL, 1);

    /* ── Send initial octave (0) to Board A on startup ──── */
    {
        uint8_t init_oct = 0;
        uart_comm_b_send_command(CMD_OCTAVE_SHIFT, &init_oct, 1);
        ESP_LOGI(TAG, "→ Initial octave 0 sent to Board A");
    }

    /* ── Main loop: handle serial commands ────────────── */
    for (;;) {
        command.run();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}