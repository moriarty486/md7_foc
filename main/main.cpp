/*
 * Dual BLDC Motor FOC Control with AS5600 Sensors
 *
 * Motor 1: PWM pins 32, 33, 25  — MCPWM group 0
 * Motor 2: PWM pins 26, 27, 14  — MCPWM group 1
 * Sensor 1 (AS5600): SCL=19, SDA=18  — I2C_NUM_0
 * Sensor 2 (AS5600): SCL=23, SDA=5   — I2C_NUM_1
 */

#include "esp_log.h"
#include "esp_simplefoc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>

static const char *TAG = "FOC";

/* ── Motor 1 ──────────────────────────────────────────────── */
static BLDCMotor motor1(6); // pole-pair count — change to match your motor
static BLDCDriver3PWM driver1(32, 33, 25); // phA, phB, phC
static AS5600 sensor1(I2C_NUM_0, GPIO_NUM_18,
					  GPIO_NUM_19); // I2C port 0, SCL, SDA

/* ── Motor 2 ──────────────────────────────────────────────── */
static BLDCMotor motor2(6); // pole-pair count — change to match your motor
static BLDCDriver3PWM driver2(26, 27, 14); // phA, phB, phC
static AS5600 sensor2(I2C_NUM_1, GPIO_NUM_5,
					  GPIO_NUM_23); // I2C port 1, SCL, SDA

/* ── FOC loop task for Motor 1 ────────────────────────────── */
static void motor1_task(void *arg) {
	ESP_LOGI(TAG, "Motor 1 task started");
	for (;;) {
		motor1.loopFOC();
		motor1.move();
		vTaskDelay(pdMS_TO_TICKS(1));
	}
}

/* ── FOC loop task for Motor 2 ────────────────────────────── */
static void motor2_task(void *arg) {
	ESP_LOGI(TAG, "Motor 2 task started");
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
	 *  Sensor 1 — AS5600 on I2C0  (SCL=19, SDA=18)
	 * ───────────────────────────────────────────────────── */
	sensor1.init();

	/* ─────────────────────────────────────────────────────
	 *  Sensor 2 — AS5600 on I2C1  (SCL=23, SDA=5)
	 * ───────────────────────────────────────────────────── */
	sensor2.init();

	/* ─────────────────────────────────────────────────────
	 *  Driver 1 — MCPWM group 0   (pins 32, 33, 25)
	 * ───────────────────────────────────────────────────── */
	driver1.voltage_power_supply = 12;
	driver1.voltage_limit = 11;
	driver1.init(0); // MCPWM group 0

	/* ─────────────────────────────────────────────────────
	 *  Driver 2 — MCPWM group 1   (pins 26, 27, 14)
	 * ───────────────────────────────────────────────────── */
	driver2.voltage_power_supply = 12;
	driver2.voltage_limit = 11;
	driver2.init(1); // MCPWM group 1

	/* ─────────────────────────────────────────────────────
	 *  Motor 1 configuration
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
	motor1.target = 5; // initial target velocity (rad/s)
	ESP_LOGI(TAG, "Motor 1 5.5 ready");

	/* ─────────────────────────────────────────────────────
	 *  Motor 2 configuration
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
	motor2.target = 5; // initial target velocity (rad/s)
	ESP_LOGI(TAG, "Motor 2 5.5 ready");

	/* ─────────────────────────────────────────────────────
	 *  Commander — serial command interface
	 *  Use serial commands like: test github
	 *    M1.0    → set motor 1 target to 1.0 rad/s
	 *    N2.5    → set motor 2 target to 2.5 rad/s
	 *    A       → full motor 1 command interface
	 *    B       → full motor 2 command interface
	 * ───────────────────────────────────────────────────── */
	static Commander command = Commander(Serial);

	command.add(
		'A', [](char *cmd) { command.motor(&motor1, cmd); }, (char *)"motor 1");
	command.add(
		'B', [](char *cmd) { command.motor(&motor2, cmd); }, (char *)"motor 2");

	ESP_LOGI(TAG, "Starting FOC tasks...GGCS");

	/* ── Launch motor control tasks on separate cores ──── */
	xTaskCreatePinnedToCore(motor1_task, "motor1", 4096, NULL, 5, NULL, 0);
	xTaskCreatePinnedToCore(motor2_task, "motor2", 4096, NULL, 5, NULL, 1);

	/* ── Main loop: handle serial commands ────────────── */
	for (;;) {
		command.run();
		vTaskDelay(pdMS_TO_TICKS(1));
	}
}
