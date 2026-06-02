/*
 * Dual BLDC Motor FOC Control with MT6701QT SSI Sensors
 *
 * Motor 0 — Detent knob (voltage torque mode, LOCKED).
 *           Twist to any position and it stays there;
 *           notches click at each octave step (~72°).
 * Motor 1 — DJ mixer‑style disc (velocity mode).
 *
 * SSI sensor topology (separate SPI hosts for isolation):
 *   - SPI2_HOST: M0  MT6701  (CLK=IO18, DO=IO19, CSN=IO21)
 *   - SPI3_HOST: M1  MT6701  (CLK=IO5,  DO=IO23, CSN=IO22)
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
#include "mt6701_ssi.h"
#include "pin_config_b.h"
#include <math.h>
#include <stdio.h>

static const char *TAG = "FOC";



/* ─────────────────────────────────────────────────────────────────
 *  Detent knob parameters (Motor 0) — voltage torque mode
 *
 *  Spring pulls toward region center; damping smooths the return.
 *  Velocity LPF (below) filters encoder noise that would otherwise
 *  feed through the damping term and cause jitter.
 * ───────────────────────────────────────────────────────────────── */
#define KNOB_SPRING_STRENGTH    1.8f             /* V — strong pull overcomes stiction */
#define KNOB_NOTCH_STRENGTH     0.18f            /* V — detent click at boundaries   */
#define KNOB_DAMPING            0.18f            /* V/(rad/s) — light damping        */
#define KNOB_STEP_RAD           ((2.0f * (float)M_PI) / 5.0f)  /* 72° per octave, 5 equal regions */
#define KNOB_RESEND_MS          200              /* periodic re-send interval         */
#define KNOB_NOTCH_WIDTH        0.15f            /* rad — width of each boundary notch */

/* ── Knob state ────────────────────────────────────────────────── */
static int8_t   s_last_octave   = 0;
static uint32_t s_last_send_ms  = 0;
static float    s_angle_offset  = 0.0f;  /* zero‑point calibration   */

/* ── Sensor 0 — MT6701QT SSI on SPI2_HOST (CLK=IO18, DO=IO19, CSN=IO21) ── */
static MT6701SSI sensor0((gpio_num_t)PIN_M0_ENCODER_CSN,
                          (gpio_num_t)PIN_M0_ENCODER_SCL,
                          (gpio_num_t)PIN_M0_ENCODER_SDA,
                          SPI2_HOST);

/* ── Sensor 1 — MT6701QT SSI on SPI3_HOST (CLK=IO5,  DO=IO23, CSN=IO22) ── */
static MT6701SSI sensor1((gpio_num_t)PIN_M1_ENCODER_CSN,
                          (gpio_num_t)PIN_M1_ENCODER_SCL,
                          (gpio_num_t)PIN_M1_ENCODER_SDA,
                          SPI3_HOST);

/* ── Motor 0 — Detent knob (torque mode) ────────────────────────── */
static BLDCMotor motor0(7);                    /* pole-pair count */
static BLDCDriver3PWM driver0(32, 33, 25);     /* phA, phB, phC — MCPWM group 0 */

/* ── Motor 1 — DJ mixer disc (velocity mode) ─────────────────────── */
static BLDCMotor motor1(7);                    /* pole-pair count */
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

    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1);   /* 1 kHz loop */

    int8_t current_octave = 0;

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

        /* ── Linear spring — pulls toward region center ──
         *   Centers at raw·step: -144°, -72°, 0°, +72°, +144°    */
        float region_center  = (float)raw * KNOB_STEP_RAD;
        float error          = a - region_center;
        float spring_torque  = -KNOB_SPRING_STRENGTH * error;

        /* ── Anti‑stiction nudge ────────────────────────────
         *   When the knob is stationary near center, the linear
         *   spring may be too weak to overcome motor stiction.
         *   Apply a 0.5V nudge toward center — only at low
         *   velocity so it disengages once movement starts,
         *   preventing limit‑cycle oscillation.               */
        if (fabsf(velocity) < 0.5f && fabsf(error) > 0.01f) {
            if (fabsf(spring_torque) < 0.5f) {
                spring_torque = (error > 0.0f) ? -0.5f : 0.5f;
            }
        }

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
        } else if ((now_ms - s_last_send_ms) >= KNOB_RESEND_MS) {
            /* Periodic re‑send while stable */
            s_last_send_ms = now_ms;
            uint8_t payload = (uint8_t)s_last_octave;
            uart_comm_b_send_command(CMD_OCTAVE_SHIFT, &payload, 1);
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

    uint32_t last_print_ms = 0;

    for (;;) {
        motor1.loopFOC();
        motor1.move();

        /* ── Print encoder angle + mag field status (every 50 ms) ── */
        uint32_t now_ms = esp_timer_get_time() / 1000;
        if ((now_ms - last_print_ms) >= 50) {
            last_print_ms = now_ms;
            float raw_deg0 = sensor0.getSensorAngle() * 180.0f / (float)M_PI;
            float raw_deg1 = sensor1.getSensorAngle() * 180.0f / (float)M_PI;

            /* ── Magnetic field flags ─────────────────────── */
            const char *mag0 = "OK";
            if (sensor0.isMagTooStrong()) mag0 = "HI";
            if (sensor0.isMagTooWeak())   mag0 = "LO";
            if (sensor0.isMagTooStrong() && sensor0.isMagTooWeak()) mag0 = "??";

            const char *mag1 = "OK";
            if (sensor1.isMagTooStrong()) mag1 = "HI";
            if (sensor1.isMagTooWeak())   mag1 = "LO";
            if (sensor1.isMagTooStrong() && sensor1.isMagTooWeak()) mag1 = "??";

            ESP_LOGI(TAG, "MT6701 Encoder: M0=%.1f° mag=%s  M1=%.1f° mag=%s",
                     (double)raw_deg0, mag0,
                     (double)raw_deg1, mag1);
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

/* ─────────────────────────────────────────────────────────────────
 *  app_main
 * ───────────────────────────────────────────────────────────────── */
extern "C" void app_main(void)
{
    /* ── Suppress non-encoder log output ───────────────── */
    esp_log_level_set("*", ESP_LOG_WARN);
    esp_log_level_set(TAG, ESP_LOG_INFO);  /* allow only FOC tag INFO */

    Serial.begin(115200);  /* needed for Commander input */

    /* ── UART — inter‑board command link
     *  RX=GPIO16 ← Board A TX (GPIO3)
     *  TX=GPIO4  → Board A RX (GPIO46)
     * ───────────────────────────────────────────────────── */
    uart_comm_b_init(115200);

    /* ─────────────────────────────────────────────────────
     *  Sensor 0 — MT6701QT SSI (SPI2: CLK=IO18, DO=IO19, CSN=IO21)
     * ───────────────────────────────────────────────────── */
    sensor0.init();

    /* ── Sensor 1 — MT6701QT SSI (SPI3: CLK=IO5,  DO=IO23, CSN=IO22)
     * ───────────────────────────────────────────────────── */
    sensor1.init();

    /* ── Driver 0 — MCPWM group 0 (pins 32, 33, 25)
     * ───────────────────────────────────────────────────── */
    driver0.voltage_power_supply = 5;
    driver0.voltage_limit = 4.5;
    driver0.init(0);

    /* ─────────────────────────────────────────────────────
     *  Driver 1 — MCPWM group 1 (pins 26, 27, 14)
     * ───────────────────────────────────────────────────── */
    driver1.voltage_power_supply = 5;
    driver1.voltage_limit = 4.5;
    driver1.init(1);

    /* ─────────────────────────────────────────────────────
     *  Motor 0 — Detent knob (voltage torque mode — LOCKED)
     *
     *  Voltage control is the correct choice for haptic
     *  detent feedback.  Current sense is deliberately
     *  excluded to prevent accidental foc_current switching
     *  (which would shake violently without proper PI tuning
     *  and sensor calibration).
     * ───────────────────────────────────────────────────── */
    motor0.linkSensor(&sensor0);
    motor0.linkDriver(&driver0);
    motor0.foc_modulation = FOCModulationType::SpaceVectorPWM;
    motor0.controller = MotionControlType::torque;
    motor0.torque_controller = TorqueControlType::voltage;
    motor0.voltage_limit = 4.5;
    motor0.voltage_sensor_align = 0.8;

    /* ── Velocity LPF: filters encoder differentiation noise
     *     so the damping term acts on real mechanical velocity,
     *     not sensor jitter.  5 ms time constant at 1 kHz loop. */
    motor0.LPF_velocity.Tf = 0.0015f;

    motor0.init();
    motor0.initFOC();

    /* ── Re-assert voltage mode: initFOC may reset defaults.
     *     This prevents the Commander 'ATC2' from switching
     *     to foc_current (which needs linked current_sense). */
    motor0.torque_controller = TorqueControlType::voltage;

    /* Auto‑calibrate zero: after initFOC the motor shaft rests at its
     * electrical zero.  Read the actual shaft angle and use it as the
     * reference so region centers align with physical knob positions. */
    vTaskDelay(pdMS_TO_TICKS(500));  /* let the shaft settle */
    s_angle_offset = motor0.shaft_angle;

    /* ── Motor 1 — DJ mixer disc (velocity control)
     * ───────────────────────────────────────────────────── */
    motor1.linkSensor(&sensor1);
    motor1.linkDriver(&driver1);
    motor1.foc_modulation = FOCModulationType::SpaceVectorPWM;
    motor1.controller = MotionControlType::velocity;

    motor1.PID_velocity.P = 0.02f;
    motor1.PID_velocity.I = 4.0f;
    motor1.voltage_limit = 4.5;
    motor1.voltage_sensor_align = 0.8;
    motor1.LPF_velocity.Tf = 0.00f;

    motor1.init();
    motor1.initFOC();
    motor1.target = 5;

    /* ── Commander — serial command interface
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
        }, (char *)"calibrate zero");

    xTaskCreatePinnedToCore(motor0_knob_task, "motor0_knob",
                            4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(motor1_disc_task, "motor1_disc",
                            4096, NULL, 5, NULL, 1);

    /* ── Send initial octave (0) to Board A on startup ──── */
    {
        uint8_t init_oct = 0;
        uart_comm_b_send_command(CMD_OCTAVE_SHIFT, &init_oct, 1);
    }

    /* ── Main loop: handle serial commands ────────────── */
    for (;;) {
        command.run();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}