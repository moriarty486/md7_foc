/*
 * Dual BLDC Motor FOC Control with AS5600 Sensors
 *
 * Motor 0 — Detent knob (torque mode).  Twist to any position and it
 *           stays there; notches click at each octave step (~45°).
 * Motor 1 — DJ mixer‑style disc (velocity mode).
 *
 * I²C sensor topology:
 *   - HW I2C_NUM_0 (IO18=SCL, IO19=SDA): Sensor 1 (AS5600 Motor 0, addr 0x36)
 *   - HW I2C_NUM_1 (IO5=SCL,  IO23=SDA): Sensor 2 (AS5600 Motor 1, addr 0x36)
 *
 * Inter-board communication:
 *   - UART1 (RX=GPIO16 ← Board A TX/GPIO3, TX=GPIO4 → Board A RX/GPIO46)
 *   - Receives framed motor commands from Board A at 115200 baud
 *   - Sends CMD_OCTAVE_SHIFT notifications when knob crosses thresholds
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
 *  Detent knob parameters (Motor 0)
 *
 *  Each octave region has a local spring pulling toward its center.
 *  Detent notches at the boundaries between regions create tactile
 *  clicks when crossing from one octave to the next.
 *  Damping resists motion so the wheel doesn't free‑spin.
 * ───────────────────────────────────────────────────────────────── */
#define KNOB_SPRING_STRENGTH    6.0f             /* local spring toward region center */
#define KNOB_NOTCH_STRENGTH     3.5f             /* detent feel at region boundaries  */
#define KNOB_DAMPING            0.8f             /* velocity damping                  */
#define KNOB_STEP_RAD           ((2.0f * (float)M_PI) / 5.0f)  /* 72° per octave, 5 equal regions */
#define KNOB_RESEND_MS          200              /* periodic re-send interval         */
#define KNOB_NOTCH_WIDTH        0.15f            /* rad — width of each boundary notch */

/* ── Knob state ────────────────────────────────────────────────── */
static int8_t   s_last_octave   = 0;
static uint32_t s_last_send_ms  = 0;
static float    s_angle_offset  = 0.0f;  /* zero‑point calibration   */

/* ── Sensor 1 — AS5600 on I2C_NUM_0 (SCL=IO18, SDA=IO19) ────────── */
static AS5600 sensor1(I2C_NUM_0, GPIO_NUM_18, GPIO_NUM_19);

/* ── Sensor 2 — AS5600 on I2C_NUM_1 (SCL=IO5, SDA=IO23) ─────────── */
static AS5600 sensor2(I2C_NUM_1, GPIO_NUM_5, GPIO_NUM_23);

/* ── Motor 0 — Detent knob (torque mode) ────────────────────────── */
static BLDCMotor motor0(6);                    /* pole-pair count */
static BLDCDriver3PWM driver0(32, 33, 25);     /* phA, phB, phC — MCPWM group 0 */

/* ── Motor 1 — DJ mixer disc (velocity mode) ─────────────────────── */
static BLDCMotor motor1(6);                    /* pole-pair count */
static BLDCDriver3PWM driver1(26, 27, 14);     /* phA, phB, phC — MCPWM group 1 */

/* ─────────────────────────────────────────────────────────────────
 *  Motor 0 task — Detent knob with swipe‑to‑shift octaves.
 *
 *  Each octave region has a local spring that pulls the knob
 *  toward the region center.  Boundaries between regions have
 *  detent notches that click when crossed.
 *
 *  5 equal regions across 360° (72° each):
 *    raw=-2  →  center -144°  →  octave -1
 *    raw=-1  →  center  -72°  →  octave  0
 *    raw= 0  →  center    0°  →  octave +1
 *    raw=+1  →  center  +72°  →  octave +2
 *    raw=+2  →  center +144°  →  octave +3
 * ───────────────────────────────────────────────────────────────── */
static void motor0_knob_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Motor 0 detent-knob task started");

    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1);   /* 1 kHz loop */

    int8_t current_octave = 0;
    uint32_t last_angle_print_ms = 0;

    for (;;) {
        /* ── FOC current sensing ───────────────────────── */
        motor0.loopFOC();

        /* ── Read mechanical angle & velocity ──────────── */
        float raw_angle = motor0.shaft_angle;           /* rad */
        float angle     = raw_angle - s_angle_offset;   /* calibrated */
        float velocity  = motor0.shaft_velocity;        /* rad/s */

        /* ── Normalise to [-π, +π] ────────────────────── */
        float a = fmodf(angle, 2.0f * (float)M_PI);
        if (a >  (float)M_PI) a -= 2.0f * (float)M_PI;
        if (a < -(float)M_PI) a += 2.0f * (float)M_PI;

        /* ── Determine current octave region ─────────────
         *   5 equal regions, 72° each.
         *   raw = -2..+2  →  octave = raw+1  (-1..+3)    */
        int raw = (int)roundf(a / KNOB_STEP_RAD);
        if (raw < -2) raw = -2;
        if (raw >  2) raw =  2;
        int8_t new_oct = (int8_t)(raw + 1);

        /* ── Local spring — pulls toward region center ───
         *   Centers at raw·step: -144°, -72°, 0°, +72°, +144° */
        float region_center  = (float)raw * KNOB_STEP_RAD;
        float spring_torque  = -KNOB_SPRING_STRENGTH * (a - region_center);

        /* ── Detent notches at boundaries BETWEEN regions ─
         *   Boundaries sit midway between adjacent centers:
         *   (i + 0.5)·KNOB_STEP_RAD for i = -2 … 1.
         *   sin(π·dist/width) — pushes AWAY from boundary
         *   on both sides, toward the nearest region center.
         *   Works WITH the spring, not against it.          */
        float notch_torque = 0.0f;
        for (int i = -2; i <= 1; i++) {
            float boundary = ((float)i + 0.5f) * KNOB_STEP_RAD;
            float dist     = a - boundary;
            if (fabsf(dist) < KNOB_NOTCH_WIDTH) {
                notch_torque += KNOB_NOTCH_STRENGTH
                                * sinf(dist * (float)M_PI / KNOB_NOTCH_WIDTH);
            }
        }

        /* Torque = local spring + boundary notches + damping.
         * Spring pulls to region center; notches push away
         * from boundaries — both forces align.              */
        float torque = spring_torque + notch_torque - KNOB_DAMPING * velocity;

        motor0.target = torque;
        motor0.move();

        /* ── Send on change + periodic re‑send ────────── */
        uint32_t now_ms = esp_timer_get_time() / 1000;

        if (new_oct != current_octave) {
            current_octave = new_oct;
            s_last_octave  = new_oct;
            s_last_send_ms = now_ms;

            uint8_t payload = (uint8_t)new_oct;
            uart_comm_b_send_command(CMD_OCTAVE_SHIFT, &payload, 1);
            ESP_LOGI(TAG, "→ Octave %d (angle=%.0f°)",
                     new_oct, (double)(a * 180.0f / M_PI));
        } else if ((now_ms - s_last_send_ms) >= KNOB_RESEND_MS) {
            /* Periodic re‑send while stable */
            s_last_send_ms = now_ms;
            uint8_t payload = (uint8_t)s_last_octave;
            uart_comm_b_send_command(CMD_OCTAVE_SHIFT, &payload, 1);
        }

        /* ── Realtime angle debug (every 200 ms) ──────── */
        if ((now_ms - last_angle_print_ms) >= 200) {
            last_angle_print_ms = now_ms;
            ESP_LOGI(TAG, "Knob: angle=%.1f°  oct=%d  torque=%.2f  vel=%.1f",
                     (double)(a * 180.0f / M_PI), new_oct,
                     (double)torque, (double)velocity);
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
    ESP_LOGI(TAG, "Motor 0: detent knob (octave switch)");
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
     *  Motor 0 — Detent knob (torque control)
     *  Detent notches click at each ~45° octave step.
     *  No spring — knob stays where the user leaves it.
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

    /* Auto‑calibrate zero: after initFOC the motor shaft rests at its
     * electrical zero.  Latch that angle as reference for detents. */
    vTaskDelay(pdMS_TO_TICKS(500));  /* let the shaft settle */
    s_angle_offset = 6.0f;  /* hardcoded zero-point */
    ESP_LOGI(TAG, "Motor 0 (detent knob) ready — zero=%.1f°",
             (double)(s_angle_offset * 180.0f / M_PI));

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

    /* Zero‑point calibration — send 'Z' to lock current angle as center */
    command.add(
        'Z', [](char *) {
            s_angle_offset = motor0.shaft_angle;
            ESP_LOGI(TAG, "Zero calibrated — offset=%.1f°",
                     (double)(s_angle_offset * 180.0f / M_PI));
        }, (char *)"calibrate zero");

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