/*
 * Dual BLDC Motor FOC Control with AS5600 Sensors
 *
 * I²C sensor topology:
 *   - HW I2C_NUM_0 (IO18=SCL, IO19=SDA): Sensor 1 (AS5600 Motor 0, addr 0x36)
 *   - HW I2C_NUM_1 (IO5=SCL,  IO23=SDA): Sensor 2 (AS5600 Motor 1, addr 0x36)
 *
 * Inter-board communication:
 *   - UART1 (RX=GPIO16 ← Board A TX/GPIO3, TX=GPIO4 → Board A RX/GPIO46)
 *   - Receives framed motor commands from Board A at 115200 baud
 *
 * Both AS5600 sensors run on dedicated hardware I²C ports — no sharing
 * with the inter-board UART network.
 */

#include "esp_log.h"
#include "esp_simplefoc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "uart_comm_b.h"
#include <stdio.h>

static const char *TAG = "FOC";

/* ── Sensor 1 — AS5600 on I2C_NUM_0 (SCL=IO18, SDA=IO19) ── */
static AS5600 sensor1(I2C_NUM_0, GPIO_NUM_18, GPIO_NUM_19);

/* ── Sensor 2 — AS5600 on I2C_NUM_1 (SCL=IO5, SDA=IO23) ── */
static AS5600 sensor2(I2C_NUM_1, GPIO_NUM_5, GPIO_NUM_23);

/* ── Motor 1 (hardware index 0) ─────────────────────── */
static BLDCMotor motor1(6);                    // pole-pair count
static BLDCDriver3PWM driver1(32, 33, 25);     // phA, phB, phC — MCPWM group 0

/* ── Motor 2 (hardware index 1) ─────────────────────── */
static BLDCMotor motor2(6);                    // pole-pair count
static BLDCDriver3PWM driver2(26, 27, 14);     // phA, phB, phC — MCPWM group 1

/* ── FOC loop tasks ─────────────────────────────────── */
static void motor1_task(void *arg) {
    ESP_LOGI(TAG, "Motor 1 FOC task started");
    for (;;) {
        motor1.loopFOC();
        motor1.move();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

static void motor2_task(void *arg) {
    ESP_LOGI(TAG, "Motor 2 FOC task started");
    for (;;) {
        motor2.loopFOC();
        motor2.move();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

extern "C" void app_main(void) {
    /* ── Debug output ────────────────────────────────────── */
    SimpleFOCDebug::enable();
    Serial.begin(115200);

    ESP_LOGI(TAG, "=== Dual BLDC FOC — esp_simplefoc ===");

    /* ─────────────────────────────────────────────────────
     *  UART — inter‑board command link
     *  RX=GPIO16 ← Board A TX (GPIO3)
     *  TX=GPIO4 → Board A RX (GPIO46)
     *  Receives framed motor commands at 115200 baud.
     * ───────────────────────────────────────────────────── */
    uart_comm_b_init(115200);

    /* ─────────────────────────────────────────────────────
     *  Sensor 1 — AS5600 on I2C_NUM_0 (IO18=SCL, IO19=SDA)
     * ───────────────────────────────────────────────────── */
    sensor1.init();
    ESP_LOGI(TAG, "Sensor 1 (Motor 0) initialized on I2C_NUM_0");

    /* ─────────────────────────────────────────────────────
     *  Sensor 2 — AS5600 on I2C_NUM_1 (IO5=SCL, IO23=SDA)
     * ───────────────────────────────────────────────────── */
    sensor2.init();
    ESP_LOGI(TAG, "Sensor 2 (Motor 1) initialized on I2C_NUM_1");

    /* ─────────────────────────────────────────────────────
     *  Driver 1 — MCPWM group 0 (pins 32, 33, 25)
     * ───────────────────────────────────────────────────── */
    driver1.voltage_power_supply = 12;
    driver1.voltage_limit = 11;
    driver1.init(0);

    /* ─────────────────────────────────────────────────────
     *  Driver 2 — MCPWM group 1 (pins 26, 27, 14)
     * ───────────────────────────────────────────────────── */
    driver2.voltage_power_supply = 12;
    driver2.voltage_limit = 11;
    driver2.init(1);

    /* ─────────────────────────────────────────────────────
     *  Motor 1 configuration — sensor1 on I2C_NUM_0
     * ───────────────────────────────────────────────────── */
    motor1.linkSensor(&sensor1);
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
    ESP_LOGI(TAG, "Motor 1 ready");

    /* ─────────────────────────────────────────────────────
     *  Motor 2 configuration — sensor2 on I2C_NUM_1
     * ───────────────────────────────────────────────────── */
    motor2.linkSensor(&sensor2);
    motor2.linkDriver(&driver2);
    motor2.foc_modulation = FOCModulationType::SpaceVectorPWM;
    motor2.controller = MotionControlType::velocity;

    motor2.PID_velocity.P = 0.02f;
    motor2.PID_velocity.I = 4.0f;
    motor2.voltage_limit = 11;
    motor2.voltage_sensor_align = 2;
    motor2.LPF_velocity.Tf = 0.00f;

    motor2.useMonitoring(Serial);
    motor2.init();
    motor2.initFOC();
    motor2.target = 5;
    ESP_LOGI(TAG, "Motor 2 ready");

    /* ─────────────────────────────────────────────────────
     *  Commander — serial command interface
     *    A → motor 1 commands, B → motor 2 commands
     * ───────────────────────────────────────────────────── */
    static Commander command = Commander(Serial);

    command.add(
        'A', [](char *cmd) { command.motor(&motor1, cmd); }, (char *)"motor 1");
    command.add(
        'B', [](char *cmd) { command.motor(&motor2, cmd); }, (char *)"motor 2");

    ESP_LOGI(TAG, "Starting FOC tasks...");

    xTaskCreatePinnedToCore(motor1_task, "motor1", 4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(motor2_task, "motor2", 4096, NULL, 5, NULL, 1);

    /* ── Main loop: handle serial commands ────────────── */
    for (;;) {
        command.run();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}