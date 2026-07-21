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
#include "nvs_flash.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "comm/uart_comm_b.h"
#include "core/cmd_protocol.h"
#include "motor_control_b.h"
#include "motor_cascade.h"
#include "hw/mt6701_ssi.h"
#include "core/pin_config_b.h"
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
float   s_angle_offset[2] = {0.0f, 0.0f};  /* zero‑point calibration — in sensor_direction space (FOC) */
static float s_sensor_offset[2] = {0.0f, 0.0f};  /* same calibration — in raw sensor space (phase-wire-agnostic) */

/* ── Shared haptic torque ──────────────────────────────────────
 *  Computes spring + notch torque for a detent knob.
 *  Used by both motor0_knob_task and motor1_disc_task (MODE_DETENT).
 *
 *  Parameters:
 *    a          — calibrated angle, normalised to [-π, +π] (rad)
 *    velocity   — shaft velocity (rad/s)
 *    detents    — number of detent regions (e.g. 5)
 *    region_raw — [out] which region the angle is in (-half … +half)
 *    centre     — [out] centre angle of that region (rad)
 *
 *  Returns total torque in V.                                          */
static float compute_detent_torque(float a, float velocity, int detents,
                                   int *region_raw, float *centre)
{
    float step_rad = (2.0f * (float)M_PI) / (float)detents;
    int raw = (int)roundf(a / step_rad);
    int half = detents / 2;
    if (raw < -half) raw = -half;
    if (raw >  half) raw =  half;

    float region_center = (float)raw * step_rad;
    if (region_raw) *region_raw = raw;
    if (centre)     *centre      = region_center;

    /* Linear spring toward region centre */
    float error         = a - region_center;
    float spring_torque = -KNOB_SPRING_STRENGTH * error;

    /* Anti-stiction nudge — only near centre at low velocity */
    if (fabsf(velocity) < 0.5f && fabsf(error) > 0.01f) {
        if (fabsf(spring_torque) < 0.5f) {
            spring_torque = (error > 0.0f) ? -0.5f : 0.5f;
        }
    }

    /* Detent notches at region boundaries */
    float notch_torque = 0.0f;
    for (int i = 0; i < detents; i++) {
        float boundary = ((float)i + 0.5f) * step_rad;
        float dist     = a - boundary;
        if (fabsf(dist) < KNOB_NOTCH_WIDTH) {
            notch_torque += KNOB_NOTCH_STRENGTH
                            * sinf(dist * (float)M_PI / KNOB_NOTCH_WIDTH);
        }
    }

    return spring_torque + notch_torque - KNOB_DAMPING * velocity;
}

/* ── Auto-positioning state (M0 note-tracking from Board A) ── */
bool     s_m0_auto_positioning = false;  /* extern in uart_comm_b.cpp */
bool     s_m0_octave_frozen    = false;  /* extern in uart_comm_b.cpp */
int64_t  s_m0_override_ts      = 0;      /* timestamp of last manual override */
bool     s_m0_new_target       = false;  /* set by SET_ANGLE, cleared by error detector */
static int64_t  s_m0_settle_until_us = 0;      /* suppress error detection until this time */
static float    s_m0_auto_target_rad  = 0.0f;
static int      s_m0_position_err_ms  = 0;
static float    s_m0_prev_err_deg     = 0.0f;  /* for decreasing-error detection */
#define M0_AUTO_ERR_THRESHOLD_DEG  8.0f
#define M0_AUTO_ERR_TIMEOUT_MS     50
#define M0_AUTO_SETTLE_MS          250     /* ignore errors for 250ms after new target */
#define M0_OVERRIDE_COOLDOWN_US    500000  /* ignore SET_ANGLE for 500ms after override */

/* ── Sensor 0 — MT6701QT SSI on SPI2_HOST (CLK=IO18, DO=IO19, CSN=IO21) ── */
MT6701SSI sensor0((gpio_num_t)PIN_M0_ENCODER_CSN,
                          (gpio_num_t)PIN_M0_ENCODER_SCL,
                          (gpio_num_t)PIN_M0_ENCODER_SDA,
                          SPI2_HOST);

/* ── Sensor 1 — MT6701QT SSI on SPI3_HOST (CLK=IO5,  DO=IO23, CSN=IO22) ── */
MT6701SSI sensor1((gpio_num_t)PIN_M1_ENCODER_CSN,
                          (gpio_num_t)PIN_M1_ENCODER_SCL,
                          (gpio_num_t)PIN_M1_ENCODER_SDA,
                          SPI3_HOST);

/* ── Motor 0 — Detent knob (torque mode) ────────────────────────── */
BLDCMotor motor0(7);                    /* pole-pair count */
static BLDCDriver3PWM driver0(32, 33, 25);     /* phA, phB, phC — MCPWM group 0 */

/* ── Motor 1 — DJ mixer disc (velocity mode) ─────────────────────── */
BLDCMotor motor1(7);                    /* pole-pair count */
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
        float angle     = raw_angle - s_angle_offset[0];   /* calibrated */
        float velocity  = motor0.shaft_velocity;        /* rad/s */

        /* ── Normalise to [-π, +π] ────────────────────── */
        float a = fmodf(angle, 2.0f * (float)M_PI);
        if (a >  (float)M_PI) a -= 2.0f * (float)M_PI;
        if (a < -(float)M_PI) a += 2.0f * (float)M_PI;

        /* ── Compute detent torque + region info ────── */
        int raw;
        float region_center;
        float detent_torque = compute_detent_torque(a, velocity,
                                    (int)s_detents[0], &raw, &region_center);
        float step_rad = (2.0f * (float)M_PI) / (float)s_detents[0];

        /* Hysteresis: within 3° of boundary → keep previous octave */
        float dist_from_center = a - region_center;
        bool near_boundary = (fabsf(dist_from_center) > (step_rad * 0.5f - 0.052f));
        int8_t new_oct;
        if (!near_boundary) {
            new_oct = (int8_t)raw;      /* CCW → +octave */
        } else {
            new_oct = current_octave;  /* stay in current region */
        }

        /* Torque computation — skip if motor is in angle-control mode
         * (e.g. during calibration or auto-positioning move).
         * The angle-control routine sets target directly. */
        float torque;
        if (motor0.controller == MotionControlType::angle) {
            /* Let external control handle the target — no override */
            s_m0_auto_target_rad = motor0.target - s_angle_offset[0];
            motor0.move();
        } else if (motor_control_get_mode(0) == MOTOR_MODE_FREE_SPIN) {
            torque = 0.0f;
            motor0.target = torque;
            motor0.move();
        } else {
            /* Cascade override: angle control for M0 (wide detents) */
            if (motor_control_override_is_active(0)) {
                float target_deg = motor_control_get_override_angle(0);
                float target_rad = target_deg * (float)M_PI / 180.0f + s_angle_offset[0];
                motor0.controller = MotionControlType::angle;
                motor0.P_angle.P = 20.0f;
                motor0.target = target_rad;
                motor0.move();
            } else {
                torque = detent_torque;
                motor0.target = torque;
                motor0.move();
            }
        }

        /* ── Apply any active haptic / cascade nudge to M0 ── */
        extern float motor_control_get_haptic_voltage(uint8_t motor_idx);
        float haptic_m0 = motor_control_get_haptic_voltage(0);
        if (haptic_m0 != 0.0f) {
            motor0.target += haptic_m0;
            motor0.move();
        }

        /* ── Auto-positioning error detection ────────────
         *  Distinguishes PID transit (error decreasing) from user grab
         *  (error increasing or sustained).  Only accumulates when the
         *  knob is being pulled AWAY from the target, not during normal
         *  motor transit toward it. */
        if (s_m0_auto_positioning) {
            /* New target from Board A → reset error history so the first
             * comparison doesn't see a spurious "increase" from the old note. */
            if (s_m0_new_target) {
                s_m0_new_target = false;
                s_m0_settle_until_us = esp_timer_get_time() + (M0_AUTO_SETTLE_MS * 1000);
                s_m0_position_err_ms = 0;
                s_m0_prev_err_deg = 0.0f;
            }

            /* Skip error detection during PID transit settle window */
            if (esp_timer_get_time() >= s_m0_settle_until_us) {
                /* Circular distance — handles multi-turn wrap-around */
                float diff = a - s_m0_auto_target_rad;
                while (diff >  (float)M_PI) diff -= 2.0f * (float)M_PI;
                while (diff < -(float)M_PI) diff += 2.0f * (float)M_PI;
                float pos_err_deg = fabsf(diff) * 180.0f / (float)M_PI;

                if (pos_err_deg <= M0_AUTO_ERR_THRESHOLD_DEG) {
                    /* Within threshold — motor is on target, safe to reset */
                    s_m0_position_err_ms = 0;
                    s_m0_prev_err_deg = pos_err_deg;
                } else if (pos_err_deg < s_m0_prev_err_deg) {
                    /* Error decreasing — PID is moving motor toward target.
                     * This is normal transit, not a user grab.  Reset counter. */
                    s_m0_position_err_ms = 0;
                    s_m0_prev_err_deg = pos_err_deg;
                } else {
                    /* Error steady or increasing — user may be pulling knob away */
                    s_m0_position_err_ms++;
                    s_m0_prev_err_deg = pos_err_deg;
                    if (s_m0_position_err_ms > M0_AUTO_ERR_TIMEOUT_MS) {
                        /* User grabbed knob — cancel auto-positioning, restore detents */
                        s_m0_override_ts = esp_timer_get_time();
                        s_m0_position_err_ms = 0;
                        motor_control_set_mode(0, MOTOR_MODE_DETENT);
                        /* Notify Board A */
                        uint8_t data[1] = { 0 };  /* motor 0 */
                        uart_comm_b_send_command(CMD_MANUAL_OVERRIDE, data, 1);

                        /* Compute nearest detent angle for logging */
                        float a_deg = a * 180.0f / (float)M_PI;
                        float detent = roundf(a_deg / 72.0f) * 72.0f;
                        if (detent > 144.0f) detent = 144.0f;
                        if (detent < -144.0f) detent = -144.0f;
                        if (detent < 0.0f) detent += 360.0f;

                        ESP_LOGI(TAG, "M0: manual override → DETENT (err=%.1f°, snap=%.0f°)",
                                 (double)pos_err_deg, (double)detent);
                    }
                }
            }
        }

        /* ── Update octave with hysteresis + debounce ───
         *  Only when NOT auto-positioning — during auto-tracking
         *  the motor is at arbitrary note positions, not detent centers,
         *  so octave detection would report garbage values. */
        uint32_t now_ms = esp_timer_get_time() / 1000;

        if (!s_m0_auto_positioning && !s_m0_octave_frozen
            && motor_control_get_mode(0) == MOTOR_MODE_DETENT
            && !motor_cascade_is_active()
            && new_oct != current_octave) {
            static int8_t  s_debounce_oct = -99;
            static uint32_t s_debounce_ms  = 0;

            if (new_oct != s_debounce_oct) {
                s_debounce_oct = new_oct;
                s_debounce_ms  = now_ms;
            } else if ((now_ms - s_debounce_ms) >= 80) {
                current_octave = new_oct;
                s_last_octave  = new_oct;
                s_debounce_oct = -99;

                /* Log the detent angle: raw = -new_oct, detent = raw × 72° */
                float det_deg = (float)new_oct * 72.0f;
                if (det_deg < 0.0f) det_deg += 360.0f;
                ESP_LOGI(TAG, "Octave %+d → detent %.0f°", new_oct,
                         (double)det_deg);
            }
        }

        /* ── Periodic status packet: both angles + octave every 5ms ─── */
        static uint32_t s_last_status_ms = 0;
        if ((now_ms - s_last_status_ms) >= 5) {
            s_last_status_ms = now_ms;

            int m0_det = (int)s_detents[0];
            int m1_det = (int)s_detents[1];
            float m0_step = 360.0f / (float)m0_det;
            float m1_step = 360.0f / (float)m1_det;

            /* ── FOC-space: angles + cascade (phase-dependent, matches SET_ANGLE) ── */
            float m0_foc_deg = a * 180.0f / (float)M_PI;
            if (m0_foc_deg < 0.0f) m0_foc_deg += 360.0f;
            float m1_foc_raw = (motor1.shaft_angle - s_angle_offset[1]) * 180.0f / (float)M_PI;
            float m1_foc_deg = fmodf(m1_foc_raw, 360.0f);
            if (m1_foc_deg < 0.0f) m1_foc_deg += 360.0f;
            uint16_t a0 = (uint16_t)(m0_foc_deg * 100.0f);
            uint16_t a1 = (uint16_t)(m1_foc_deg * 100.0f);

            int m0_notch_foc = (int)roundf(m0_foc_deg / m0_step) % m0_det;
            int m1_notch_foc = (int)roundf(m1_foc_deg / m1_step) % m1_det;
            if (m0_notch_foc < 0) m0_notch_foc += m0_det;
            if (m1_notch_foc < 0) m1_notch_foc += m1_det;

            /* ── M0→M1 cascade (uses FOC-space notches) ── */
            bool cascade_changed;
            uint8_t m1_foc_out = (uint8_t)m1_notch_foc;
            motor_cascade_update((uint8_t)m0_notch_foc, m1_foc_out, m0_det, m1_det,
                                 &m1_foc_out, &cascade_changed);

            /* ── Raw-sensor notches for Board A menu browsing (phase-wire-agnostic).
             *  When sensor_direction = -1, FOC angle moves opposite to raw sensor,
             *  so invert the notch index.  No extra SPI reads — avoids cross-core
             *  contention on SPI3 (M1 sensor accessed from both cores). ── */
            int m0_notch_sensor = m0_notch_foc;
            int m1_notch_sensor = m1_notch_foc;
            if ((int)motor0.sensor_direction < 0) {
                m0_notch_sensor = (m0_det - 1) - m0_notch_sensor;
                if (m0_notch_sensor < 0) m0_notch_sensor += m0_det;
            }
            if ((int)motor1.sensor_direction < 0) {
                m1_notch_sensor = (m1_det - 1) - m1_notch_sensor;
                if (m1_notch_sensor < 0) m1_notch_sensor += m1_det;
            }

            uint8_t payload[7] = {
                (uint8_t)(a0 >> 8), (uint8_t)(a0 & 0xFF),
                (uint8_t)(a1 >> 8), (uint8_t)(a1 & 0xFF),
                (uint8_t)current_octave,
                (uint8_t)m0_notch_sensor, (uint8_t)m1_notch_sensor
            };
            uart_comm_b_send_command(CMD_MOTOR_STATUS, payload, 7);
        }

        /* ── Periodic magnet field check (every 1 s) ─── */
        static uint32_t s_last_mag_check_ms = 0;
        if ((now_ms - s_last_mag_check_ms) >= 1000) {
            s_last_mag_check_ms = now_ms;
            uint8_t m0_st = sensor0.getFieldStatus();
            uint8_t m1_st = sensor1.getFieldStatus();
            bool m0_strong = sensor0.isMagTooStrong();
            bool m0_weak   = sensor0.isMagTooWeak();
            bool m1_strong = sensor1.isMagTooStrong();
            bool m1_weak   = sensor1.isMagTooWeak();

            if (m0_strong || m0_weak || m1_strong || m1_weak) {
                ESP_LOGW(TAG, "MAG: M0 st=0x%02X%s%s  M1 st=0x%02X%s%s",
                     m0_st,
                     m0_strong ? " HIGH" : "",
                     m0_weak   ? " LOW"  : "",
                     m1_st,
                     m1_strong ? " HIGH" : "",
                     m1_weak   ? " LOW"  : "");
            }
        }

        vTaskDelayUntil(&last_wake, period);
    }
}

/* ─────────────────────────────────────────────────────────────────
 *  Motor 1 task — DJ mixer‑style disc (velocity control)
 *
 *  Phase 1.2: Applies velocity damping so the disc feels like
 *  a heavy knob, not a free-spinning flywheel.  Detent clicks
 *  are not yet implemented (requires per-mode haptic logic).
 * ───────────────────────────────────────────────────────────────── */
static void motor1_disc_task(void *arg)
{
    (void)arg;

    #define DISC_DAMPING  0.8f   /* V/(rad/s) — moderate flywheel friction */
    #define DISC_DEADBAND 0.6f   /* rad/s — below this, zero torque (silence) */

    for (;;) {
        motor1.loopFOC();

        /* Respect FREE_SPIN mode — zero torque, no damping */
        /* Also skip when in angle-control mode (e.g. snap-to-zero) */
        if (motor1.controller == MotionControlType::angle) {
            /* Let external angle control handle movement — no override */
        } else if (motor_control_get_mode(1) == MOTOR_MODE_FREE_SPIN) {
            motor1.target = 0.0f;
        } else if (motor_control_get_mode(1) == MOTOR_MODE_DETENT) {
            /* Cascade override: angle control for M1 */
            if (motor_control_override_is_active(1)) {
                float target_deg = motor_control_get_override_angle(1);
                float target_rad = target_deg * (float)M_PI / 180.0f + s_angle_offset[1];
                motor1.controller = MotionControlType::angle;
                motor1.P_angle.P = 20.0f;
                motor1.target = target_rad;
            } else {
                /* ── Same detent haptics as motor 0 ──────────── */
                float raw_angle = motor1.shaft_angle;
            float angle     = raw_angle - s_angle_offset[1];
            float velocity  = motor1.shaft_velocity;

            float a = fmodf(angle, 2.0f * (float)M_PI);
            if (a >  (float)M_PI) a -= 2.0f * (float)M_PI;
            if (a < -(float)M_PI) a += 2.0f * (float)M_PI;

            float torque = compute_detent_torque(a, velocity,
                                                 (int)s_detents[1], NULL, NULL);
            motor1.target = torque;
            }
        } else if (motor_control_get_mode(1) == MOTOR_MODE_SPRING_RETURN) {
            /* ── Spring-return to zero ───────────────────
             *  Torque proportional to angular displacement
             *  from calibrated zero, plus velocity damping.
             *  Used for mod wheels and split-zone knobs.   */
            float raw_angle = motor1.shaft_angle;
            float angle     = raw_angle - s_angle_offset[1];
            float velocity  = motor1.shaft_velocity;
            #define SPRING_RETURN_K   1.5f   /* spring stiffness (N·m/rad) */
            #define SPRING_RETURN_D   0.6f   /* damping (N·m·s/rad) */

            /* Normalise angle to [-PI, PI] */
            float a = fmodf(angle, 2.0f * (float)M_PI);
            if (a >  (float)M_PI) a -= 2.0f * (float)M_PI;
            if (a < -(float)M_PI) a += 2.0f * (float)M_PI;

            /* Spring torque toward zero */
            float torque = -SPRING_RETURN_K * a - SPRING_RETURN_D * velocity;

            /* Anti-stiction: if near zero and slow, fully stop */
            if (fabsf(a) < 0.03f && fabsf(velocity) < 0.3f) {
                torque = 0.0f;
            }

            motor1.target = torque;
        } else {
            /* END_STOP fallback: velocity damping */
            float vel = motor1.shaft_velocity;
            if (fabsf(vel) < DISC_DEADBAND) {
                motor1.target = 0.0f;
            } else {
                motor1.target = -DISC_DAMPING * vel;
            }
        }

        motor1.move();

        /* ── Apply any active haptic pulse (beat sync from Board A) ── */
        extern float motor_control_get_haptic_voltage(uint8_t motor_idx);
        float haptic_v = motor_control_get_haptic_voltage(1);
        if (haptic_v != 0.0f) {
            motor1.target += haptic_v;
            motor1.move();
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
    esp_log_level_set("FOC", ESP_LOG_INFO);
    esp_log_level_set("MOTOR_CTRL", ESP_LOG_INFO);
    esp_log_level_set("UART_COMM_B", ESP_LOG_INFO);
    esp_log_level_set("CASCADE", ESP_LOG_INFO);  /* calibration logs */

    /* ── NVS — persist calibration across reboots ──────── */
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    Serial.begin(115200);  /* needed for Commander input */

    /* ── UART — inter‑board command link
     *  RX=GPIO16 ← Board A TX (GPIO3)
     *  TX=GPIO4  → Board A RX (GPIO46)
     * ───────────────────────────────────────────────────── */
    uart_comm_b_init(460800);
    motor_cascade_init();

    /* ─────────────────────────────────────────────────────
     *  Sensor 0 — MT6701QT SSI (SPI2: CLK=IO18, DO=IO19, CSN=IO21)
     * ───────────────────────────────────────────────────── */
    sensor0.init();

    /* ── Sensor 1 — MT6701QT SSI (SPI3: CLK=IO5,  DO=IO23, CSN=IO22)
     * ───────────────────────────────────────────────────── */
    sensor1.init();

    /* ── Startup magnet field check ──────────────────── */
    {
        uint8_t m0_st = sensor0.getFieldStatus();
        uint8_t m1_st = sensor1.getFieldStatus();
        bool m0_ok = !sensor0.isMagTooStrong() && !sensor0.isMagTooWeak();
        bool m1_ok = !sensor1.isMagTooStrong() && !sensor1.isMagTooWeak();
        ESP_LOGI(TAG, "MAG INIT: M0 st=0x%02X %s  M1 st=0x%02X %s",
                 m0_st, m0_ok ? "OK" : (sensor0.isMagTooStrong() ? "HIGH!" : "LOW!"),
                 m1_st, m1_ok ? "OK" : (sensor1.isMagTooStrong() ? "HIGH!" : "LOW!"));
    }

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
    motor0.LPF_velocity.Tf = 0.0015f;

    motor1.linkSensor(&sensor1);
    motor1.linkDriver(&driver1);
    motor1.foc_modulation = FOCModulationType::SpaceVectorPWM;
    motor1.controller = MotionControlType::torque;
    motor1.torque_controller = TorqueControlType::voltage;
    motor1.voltage_limit = 4.5;
    motor1.voltage_sensor_align = 0.8;
    motor1.LPF_velocity.Tf = 0.0015f;  /* match M0 — stable detent damping */

    /* ── Init both motors in parallel (cuts boot time ~50%) ── */
    {
        SemaphoreHandle_t done_sem = xSemaphoreCreateCounting(2, 0);
        struct motor_init_ctx { BLDCMotor *m; SemaphoreHandle_t sem; };
        motor_init_ctx ctx0 = { &motor0, done_sem };
        motor_init_ctx ctx1 = { &motor1, done_sem };

        auto init_task = [](void *arg) {
            motor_init_ctx *ctx = (motor_init_ctx *)arg;
            ctx->m->init();
            ctx->m->initFOC();
            ctx->m->torque_controller = TorqueControlType::voltage;
            xSemaphoreGive(ctx->sem);
            vTaskDelete(NULL);
        };

        xTaskCreate(init_task, "m0_init", 4096, &ctx0, 6, NULL);
        xTaskCreate(init_task, "m1_init", 4096, &ctx1, 6, NULL);

        /* Wait for both inits to complete */
        xSemaphoreTake(done_sem, portMAX_DELAY);
        xSemaphoreTake(done_sem, portMAX_DELAY);
        vSemaphoreDelete(done_sem);
    }

    motor1.target = 0.0f;

    /* ── Zero-point calibration (per‑knob) ────────── */
    vTaskDelay(pdMS_TO_TICKS(500));  /* let the shaft settle */

    /* Try loading saved calibration from NVS */
    bool loaded = false;
    nvs_handle_t nvs_h;
    if (nvs_open("motor_cal", NVS_READONLY, &nvs_h) == ESP_OK) {
        int32_t m0_raw, m1_raw, s0_raw, s1_raw;
        if (nvs_get_i32(nvs_h, "offset_m0", &m0_raw) == ESP_OK &&
            nvs_get_i32(nvs_h, "offset_m1", &m1_raw) == ESP_OK &&
            nvs_get_i32(nvs_h, "sensor_m0", &s0_raw) == ESP_OK &&
            nvs_get_i32(nvs_h, "sensor_m1", &s1_raw) == ESP_OK) {
            s_angle_offset[0]  = *(float *)&m0_raw;
            s_angle_offset[1]  = *(float *)&m1_raw;
            s_sensor_offset[0] = *(float *)&s0_raw;
            s_sensor_offset[1] = *(float *)&s1_raw;
            loaded = true;
            ESP_LOGI(TAG, "NVS: loaded calibration M0=%.2f° M1=%.2f°",
                     (double)(s_angle_offset[0] * 180.0f / M_PI),
                     (double)(s_angle_offset[1] * 180.0f / M_PI));
        }
        nvs_close(nvs_h);
    }
    if (!loaded) {
        s_angle_offset[0] = fmodf(motor0.shaft_angle, 2.0f * (float)M_PI);
        if (s_angle_offset[0] < 0.0f) s_angle_offset[0] += 2.0f * (float)M_PI;
        s_angle_offset[1] = fmodf(motor1.shaft_angle, 2.0f * (float)M_PI);
        if (s_angle_offset[1] < 0.0f) s_angle_offset[1] += 2.0f * (float)M_PI;
        /* Raw sensor offsets — phase-wire-agnostic */
        s_sensor_offset[0] = sensor0.getSensorAngle();
        s_sensor_offset[1] = sensor1.getSensorAngle();
        ESP_LOGI(TAG, "NVS: no saved cal — using power-on position");
    }

    /* ── Log calibration summary after initFOC ── */
    ESP_LOGI(TAG, "CAL: %s  M0 sensor_dir=%d  M1 sensor_dir=%d",
             loaded ? "NVS" : "fresh",
             (int)motor0.sensor_direction, (int)motor1.sensor_direction);
    ESP_LOGI(TAG, "CAL: M0 FOC=%.1f° sensor=%.1f°  M1 FOC=%.1f° sensor=%.1f°",
             (double)(s_angle_offset[0] * 180.0f / M_PI),
             (double)(s_sensor_offset[0] * 180.0f / M_PI),
             (double)(s_angle_offset[1] * 180.0f / M_PI),
             (double)(s_sensor_offset[1] * 180.0f / M_PI));

    /* Zero torque at idle; haptic tasks override per mode. */
    motor1.target = 0.0f;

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
            s_angle_offset[0] = motor0.shaft_angle;
            s_angle_offset[1] = motor1.shaft_angle;
            s_sensor_offset[0] = sensor0.getSensorAngle();  /* raw sensor — phase-wire-agnostic */
            s_sensor_offset[1] = sensor1.getSensorAngle();
        }, (char *)"calibrate zero");

    xTaskCreatePinnedToCore(motor0_knob_task, "motor0_knob",
                            4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(motor1_disc_task, "motor1_disc",
                            4096, NULL, 5, NULL, 1);

    /* ── Snap both motors to calibrated zero on startup ── */
    vTaskDelay(pdMS_TO_TICKS(100));  /* let motor tasks start */
    motor_control_snap_both_to_zero();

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