/*
 * Dual BLDC Motor FOC Control with MT6701QT SSI Sensors
 *
 * Motor 0 — Detent knob (voltage torque mode, LOCKED).
 *           Twist to any position and it stays there;
 *           notches click at each octave step (~72°).
 * Motor 1 — DJ mixer-style disc (detent/position modes).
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
#include "md7_protocol.h"
#include "motor_control_b.h"
#include "motor_cascade.h"
#include "hw/mt6701_ssi.h"
#include "core/pin_config_b.h"
#include "fw_version.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "FOC";

/* ── USB updater board-identification handshake ────────────────────
 * The web updater sends "md7id? <8 hex token>" over the UART console and
 * expects "MD7ID:B:<version>:<token>".  It runs during boot as well as in
 * the main Commander loop, because the browser can reset the board when it
 * opens the serial port. */
static bool updater_identify_token(const char *line, size_t length,
                                   char token[9])
{
    static const char prefix[] = "md7id? ";
    const size_t prefix_len = sizeof(prefix) - 1;
    if (length != prefix_len + 8 ||
        strncmp(line, prefix, prefix_len) != 0) {
        return false;
    }
    for (size_t i = 0; i < 8; ++i) {
        char c = line[prefix_len + i];
        bool hex = (c >= '0' && c <= '9') ||
                   (c >= 'a' && c <= 'f') ||
                   (c >= 'A' && c <= 'F');
        if (!hex) return false;
    }
    memcpy(token, line + prefix_len, 8);
    token[8] = '\0';
    return true;
}

static bool updater_identify_reply(const char *line, size_t length)
{
    char token[9];
    if (!updater_identify_token(line, length, token)) return false;
    char reply[48];
    int written = snprintf(reply, sizeof(reply), "MD7ID:B:%s:%s\n",
                           FW_VERSION_STRING, token);
    if (written > 0) {
        Serial.write((const uint8_t *)reply,
                     (size_t)(written < (int)sizeof(reply) ? written : (int)sizeof(reply) - 1));
    }
    return true;
}

static volatile bool s_updater_identify_active = false;
static volatile bool s_updater_identify_stopped = false;

static void updater_identify_task(void *arg)
{
    (void)arg;
    char line[32];
    size_t length = 0;
    while (s_updater_identify_active) {
        while (Serial.available() > 0) {
            int ch = Serial.read();
            if (ch < 0) break;
            if (ch == '\n' || ch == '\r') {
                updater_identify_reply(line, length);
                length = 0;
            } else if (length + 1 < sizeof(line)) {
                line[length++] = (char)ch;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    s_updater_identify_stopped = true;
    vTaskDelete(NULL);
}



/* ─────────────────────────────────────────────────────────────────
 *  Detent knob parameters (Motor 0) — voltage torque mode
 *
 *  Spring pulls toward region center; damping smooths the return.
 *  Velocity LPF (below) filters encoder noise that would otherwise
 *  feed through the damping term and cause jitter.
 * ───────────────────────────────────────────────────────────────── */
#define DETENT_PEAK_V           1.10f  /* spring force at a detent boundary */
#define DETENT_GAIN_MAX         72.0f  /* avoids excessive gain at fine spacing */
#define DETENT_OUTPUT_MAX_V     1.50f  /* leaves voltage headroom for haptic pulses */
#define DETENT_SADDLE_START     0.50f  /* taper over outer half of each cell */
#define KNOB_DAMPING            0.05f  /* V/(rad/s) */
/* Fine-spacing haptics.  The stiff spring law below saturates as the cells
 * shrink and the disc then hunts — measured on the right disc: rock steady
 * up to 72 detents, ±1 detent wobble from 80.  Counts at or above this
 * threshold therefore use the hysteresis + click model (soft spring, sticky
 * regions) that the 101-detent volume knob and the 360-detent patch
 * selector already rely on. */
#define FINE_DETENT_THRESHOLD   80
#define FINE_GAIN_MAX_DETENTS   200    /* above this the firmer 360 gain */
#define FINE_101_GAIN_V_RAD     2.45f  /* same stiffness as stable 7-detent mode */
#define FINE_101_HYSTERESIS     0.20f  /* fraction of one detent step */
#define FINE_101_CLICK_V        1.20f
#define FINE_360_GAIN_V_RAD     3.20f  /* firmer direct spring without high-gain wobble */
#define FINE_360_HYSTERESIS     0.20f  /* fraction of one detent step */
#define FINE_360_REVERSE_HYSTERESIS 0.70f
#define FINE_360_CLICK_V        0.60f
#define FINE_360_CLICK_US       3000LL
#define COARSE_CLICK_V          0.90f
#define COARSE_CLICK_US         8000LL
#define COARSE_CLICK_MIN_VEL    0.12f

#define POSITION_VELOCITY_FILTER  0.010f  /* stable damping above SSI noise */

/* ── Power-on self-rotation test (bench) ────────────────────────
 *  Spins both motors at a fixed velocity once the startup zero snap
 *  and READY handshake have completed, so native SimpleFOC velocity
 *  mode can be verified without Board A.  Any mode/position/torque/
 *  E-stop command from Board A takes ownership back and ends the
 *  test early.  Set MOTOR_BOOT_SPIN_TEST to 0 for normal builds.
 *    20000 cdeg/s = 200 deg/s = 33 1/3 RPM
 *    MOTOR_BOOT_SPIN_MS 0 = keep spinning until commanded otherwise */
#define MOTOR_BOOT_SPIN_TEST    0   /* bench self-spin; 0 = normal build */
#define MOTOR_BOOT_SPIN_CDEG_S  20000
#define MOTOR_BOOT_SPIN_MS      0

/* ── Knob state ────────────────────────────────────────────────── */
static int8_t   s_last_octave   = 0;
float   s_angle_offset[2] = {0.0f, 0.0f};  /* zero‑point calibration */
static float s_sensor_offset[2] = {0.0f, 0.0f};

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
/* Which detent model to apply.  AUTO keeps the historical rule (fine model
 * only at very fine spacing); FINE/CLICKS force it — see motor_mode_t. */
typedef enum {
    DETENT_STYLE_AUTO = 0,   /* stiff spring below FINE_DETENT_THRESHOLD   */
    DETENT_STYLE_FINE,       /* soft spring + hysteresis + click, any count */
    DETENT_STYLE_CLICKS,     /* like FINE but with no spring at all         */
} detent_style_t;

static float compute_detent_torque(float a, float velocity, int detents,
                                   uint8_t motor_idx, uint8_t style,
                                   int *region_raw, float *centre)
{
    if (detents < 1) return 0.0f;
    if (motor_idx > 1) motor_idx = 1;

    a = fmodf(a, 2.0f * (float)M_PI);
    if (a >= (float)M_PI) a -= 2.0f * (float)M_PI;
    if (a < -(float)M_PI) a += 2.0f * (float)M_PI;

    float step_rad = (2.0f * (float)M_PI) / (float)detents;
    int half = detents / 2;
    auto wrap_region = [detents, half](int region) {
        if ((detents & 1) != 0) {
            while (region < -half) region += detents;
            while (region >  half) region -= detents;
        } else {
            while (region < -half) region += detents;
            while (region >= half) region -= detents;
        }
        return region;
    };
    int nearest_raw = wrap_region((int)roundf(a / step_rad));
    static int active_region[2] = { 0, 0 };
    static int active_detents[2] = { 0, 0 };
    static int8_t active_direction[2] = { 0, 0 };
    static int64_t click_until_us[2] = { 0, 0 };
    static float click_voltage[2] = { 0.0f, 0.0f };
    int64_t now_us = esp_timer_get_time();

    if (active_detents[motor_idx] != detents) {
        active_detents[motor_idx] = detents;
        active_region[motor_idx] = nearest_raw;
        active_direction[motor_idx] = 0;
        click_until_us[motor_idx] = 0;
    }

    int raw = nearest_raw;
    /* FINE/CLICKS always use the click model, whatever the detent count:
     * the stiff spring law saturates into a ~15 Hz hunt once the cells get
     * small (measured 6.5° peak-to-peak at 36 detents). */
    bool fine_detents = (style != DETENT_STYLE_AUTO) ||
                        detents >= FINE_DETENT_THRESHOLD;
    if (fine_detents) {
        int previous_region = active_region[motor_idx];
        raw = previous_region;
        float active_diff = a - (float)raw * step_rad;
        while (active_diff >  (float)M_PI) active_diff -= 2.0f * (float)M_PI;
        while (active_diff < -(float)M_PI) active_diff += 2.0f * (float)M_PI;
        float hysteresis = (detents == 360)
            ? FINE_360_HYSTERESIS : FINE_101_HYSTERESIS;
        float forward_threshold = (0.5f +
            (detents == 360 && active_direction[motor_idx] < 0
                ? FINE_360_REVERSE_HYSTERESIS : hysteresis)) * step_rad;
        float backward_threshold = (0.5f +
            (detents == 360 && active_direction[motor_idx] > 0
                ? FINE_360_REVERSE_HYSTERESIS : hysteresis)) * step_rad;
        while (active_diff > forward_threshold) {
            raw = wrap_region(raw + 1);
            active_diff -= step_rad;
            active_direction[motor_idx] = 1;
            forward_threshold = (0.5f + hysteresis) * step_rad;
        }
        while (active_diff < -backward_threshold) {
            raw = wrap_region(raw - 1);
            active_diff += step_rad;
            active_direction[motor_idx] = -1;
            backward_threshold = (0.5f + hysteresis) * step_rad;
        }
        active_region[motor_idx] = raw;
        if (raw != previous_region &&
            fabsf(velocity) >= COARSE_CLICK_MIN_VEL) {
            float click_v = (detents <= 101)
                ? FINE_101_CLICK_V : FINE_360_CLICK_V;
            click_voltage[motor_idx] = velocity > 0.0f ? -click_v : click_v;
            click_until_us[motor_idx] = now_us +
                (detents <= 101 ? COARSE_CLICK_US : FINE_360_CLICK_US);
        }
    } else if (raw != active_region[motor_idx]) {
        active_region[motor_idx] = raw;
        if (detents <= 24 && fabsf(velocity) >= COARSE_CLICK_MIN_VEL) {
            click_voltage[motor_idx] = velocity > 0.0f
                ? -COARSE_CLICK_V : COARSE_CLICK_V;
            click_until_us[motor_idx] = now_us + COARSE_CLICK_US;
        }
    }

    float nominal_center = (float)raw * step_rad;
    float error = a - nominal_center;
    while (error >  (float)M_PI) error -= 2.0f * (float)M_PI;
    while (error < -(float)M_PI) error += 2.0f * (float)M_PI;
    float region_center = a - error;
    if (region_raw) *region_raw = raw;
    if (centre)     *centre      = region_center;

    float gain = fine_detents
        ? (detents >= FINE_GAIN_MAX_DETENTS ? FINE_360_GAIN_V_RAD
                                            : FINE_101_GAIN_V_RAD)
        : DETENT_PEAK_V / (0.5f * step_rad);
    if (gain > DETENT_GAIN_MAX) gain = DETENT_GAIN_MAX;

    if (style == DETENT_STYLE_CLICKS) {
        /* Free positioning: no spring toward the cell centre, just damping
         * and the click pulse raised above. */
        float torque = -KNOB_DAMPING * velocity;
        if ((detents <= 24 || fine_detents) &&
            now_us < click_until_us[motor_idx]) {
            torque += click_voltage[motor_idx];
        }
        if (torque >  DETENT_OUTPUT_MAX_V) torque =  DETENT_OUTPUT_MAX_V;
        if (torque < -DETENT_OUTPUT_MAX_V) torque = -DETENT_OUTPUT_MAX_V;
        return torque;
    }

    float half_step = 0.5f * step_rad;
    float saddle_start = DETENT_SADDLE_START * half_step;
    float abs_error = fabsf(error);
    float spring_torque = -gain * error;

    if (abs_error > saddle_start) {
        float phase = (abs_error - saddle_start) /
                      (half_step - saddle_start);
        if (phase > 1.0f) phase = 1.0f;
        float taper = 0.5f * (1.0f + cosf((float)M_PI * phase));
        spring_torque *= taper;
    }

    float torque = spring_torque - KNOB_DAMPING * velocity;
    if ((detents <= 24 || fine_detents) &&
        now_us < click_until_us[motor_idx]) {
        torque += click_voltage[motor_idx];
    }
    if (torque >  DETENT_OUTPUT_MAX_V) torque =  DETENT_OUTPUT_MAX_V;
    if (torque < -DETENT_OUTPUT_MAX_V) torque = -DETENT_OUTPUT_MAX_V;
    return torque;
}

static int stable_notch_index(float angle_deg, int detents,
                              int *previous, int *previous_detents)
{
    if (detents < 1) return 0;
    float step = 360.0f / (float)detents;
    if (*previous < 0 || *previous_detents != detents) {
        *previous = (int)roundf(angle_deg / step) % detents;
        if (*previous < 0) *previous += detents;
        *previous_detents = detents;
        return *previous;
    }

    float margin = step * (detents >= FINE_DETENT_THRESHOLD
        ? FINE_101_HYSTERESIS : 0.08f);
    if (margin > 2.0f) margin = 2.0f;
    for (;;) {
        float centre = (float)(*previous) * step;
        float diff = angle_deg - centre;
        while (diff > 180.0f) diff -= 360.0f;
        while (diff < -180.0f) diff += 360.0f;

        if (diff > 0.5f * step + margin) {
            *previous = (*previous + 1) % detents;
        } else if (diff < -0.5f * step - margin) {
            *previous = (*previous - 1 + detents) % detents;
        } else {
            return *previous;
        }
    }
}

/* ── Auto-positioning state (M0 note-tracking from Board A) ── */
bool     s_m0_auto_positioning = false;  /* extern in uart_comm_b.cpp */
bool     s_m0_octave_frozen    = false;  /* extern in uart_comm_b.cpp */
int64_t  s_m0_override_ts      = 0;      /* timestamp of last manual override */
bool     s_m0_new_target       = false;  /* set by SET_ANGLE, cleared by error detector */
static int64_t  s_m0_settle_until_us = 0;      /* suppress error detection until this time */
float    s_m0_auto_target_rad  = 0.0f;  /* made extern for motor_control_b */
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
    SemaphoreHandle_t start_gate = (SemaphoreHandle_t)arg;
    xSemaphoreTake(start_gate, portMAX_DELAY);

    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1);   /* 1 kHz loop */

    int8_t current_octave = 0;
    bool sensor_faulted = false;
    bool motor_disabled = false;

    for (;;) {
        if (motor_control_system_faulted()) {
            if (!motor_disabled) {
                motor_disabled = true;
                motor0.disable();
            }
            uart_comm_b_set_ready(false);
            vTaskDelayUntil(&last_wake, period);
            continue;
        }
        /* Factory electrical test: park so the driver can be driven with
         * static vectors from the diagnostic task. */
        if (motor_control_diag_hold_active(0)) {
            motor_control_diag_hold_ack(0);
            vTaskDelayUntil(&last_wake, period);
            continue;
        }
        /* ── FOC current sensing ───────────────────────── */
        motor0.loopFOC();
        if (!sensor0.isHealthy()) {
            if (!sensor_faulted) {
                sensor_faulted = true;
                ESP_LOGE(TAG, "M0 encoder unhealthy; disabling motor control");
                motor_control_latch_fault();
                uart_comm_b_set_ready(false);
            }
        }
        motor_control_process_commands(0);

        /* ── Read mechanical angle & velocity ──────────── */
        float raw_angle = motor0.shaft_angle;           /* rad */
        float angle     = raw_angle - s_angle_offset[0];   /* calibrated */
        float velocity  = motor0.shaft_velocity;        /* rad/s */
        const int8_t m0_user_sign = motor_control_user_sign(0);

        /* ── Normalise to [-π, +π] ──────────────────────
         *  The detent law, region index, octave detector and auto-position
         *  tracking all live in the *user* frame, so both the wheel
         *  direction and the calibrated zero behave the same whichever way
         *  the phase wires are connected (see motor_control_b.cpp). */
        float u = fmodf(motor_control_user_from_cal(0, angle),
                        2.0f * (float)M_PI);
        if (u >  (float)M_PI) u -= 2.0f * (float)M_PI;
        if (u < -(float)M_PI) u += 2.0f * (float)M_PI;
        float a = u;                                    /* user angle */
        float detent_velocity = (float)m0_user_sign * velocity;

        /* ── Compute detent torque + region info ────── */
        int raw;
        float region_center;
        uint16_t m0_detents = motor_control_get_detents(0);
        motor_mode_t m0_mode = motor_control_get_mode(0);
        uint8_t m0_style =
            (m0_mode == MOTOR_MODE_HAPTIC_CLICKS) ? DETENT_STYLE_CLICKS :
            (m0_mode == MOTOR_MODE_FINE_DETENT)   ? DETENT_STYLE_FINE :
                                                    DETENT_STYLE_AUTO;
        float detent_torque = compute_detent_torque(
            a, detent_velocity, (int)m0_detents, 0, m0_style,
            &raw, &region_center);
        float step_rad = (2.0f * (float)M_PI) /
                 (float)m0_detents;

        /* Hysteresis: within 3° of boundary → keep previous octave */
        float dist_from_center = a - region_center;
        bool near_boundary = (fabsf(dist_from_center) > (step_rad * 0.5f - 0.052f));
        int8_t new_oct = current_octave;
        if (m0_style == DETENT_STYLE_AUTO && m0_detents <= 24 && !near_boundary) {
            new_oct = (int8_t)raw;      /* CCW → +octave */
        }

        bool position_ran = motor_control_run_position(0);
        bool velocity_ran = !position_ran && motor_control_run_velocity(0);
        if (!position_ran && !velocity_ran) {
            float torque = 0.0f;
            float commanded_torque = 0.0f;
            if (motor_control_is_estopped(0) ||
                motor_control_get_mode(0) == MOTOR_MODE_FREE_SPIN) {
                torque = 0.0f;
            } else if (motor_control_get_commanded_torque(0,
                                                          &commanded_torque)) {
                torque = commanded_torque;      /* already FOC (set at the API) */
            } else if (motor_control_get_mode(0) == MOTOR_MODE_DETENT ||
                       motor_control_get_mode(0) == MOTOR_MODE_HAPTIC_CLICKS ||
                       motor_control_get_mode(0) == MOTOR_MODE_FINE_DETENT) {
                /* The detent law works in the user frame; the actuator wants
                 * FOC — reflect (no-op on the reference wiring). */
                torque = (float)m0_user_sign * detent_torque;
            }
            torque += motor_control_get_haptic_voltage(0);   /* FOC volts */
            motor0.target = motor_control_apply_polarity(0, torque);
            motor0.move();
        }
        motor_control_publish_angle(0, motor0.shaft_angle);

        /* ── Auto-positioning error detection ────────────
         *  Distinguishes PID transit (error decreasing) from user grab
         *  (error increasing or sustained).  Only accumulates when the
         *  knob is being pulled AWAY from the target, not during normal
         *  motor transit toward it. */
        if (motor_control_position_allows_manual_override(0)) {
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
                        motor_control_manual_override_to_detent(0);
                        /* Notify Board A (the hold edges below do the
                         * pause/resume; this keeps Free Play's sticky flag). */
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

        if (!motor_control_position_is_active(0) && !s_m0_octave_frozen
            && motor_control_get_mode(0) == MOTOR_MODE_DETENT
            && m0_detents <= 24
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

        /* Release any beat spring-hold after it has settled */
        motor_control_beat_hold_poll();

        /* ── Periodic status packet: both angles + octave every 5ms ─── */
        static uint32_t s_last_status_ms = 0;
        if ((now_ms - s_last_status_ms) >= 5) {
            s_last_status_ms = now_ms;

            int m0_det = (int)motor_control_get_detents(0);
            int m1_det = (int)motor_control_get_detents(1);

            /* ── User-space: angles + cascade (what the knobs and Board A
             *    see; phase-wiring independent) ── */
            float m0_deg = a * 180.0f / (float)M_PI;
            if (m0_deg < 0.0f) m0_deg += 360.0f;
            float m1_deg = motor_control_get_angle_deg(1);
            /* Held against an end?  Report the limit, not the overshoot: the
             * notch is derived from this, so a knob at 0 % would otherwise
             * read 100 % through the shared 0/360 seam. */
            motor_control_limits_clamp(1, &m1_deg);
            uint16_t a0 = (uint16_t)(m0_deg * 100.0f);
            uint16_t a1 = (uint16_t)(m1_deg * 100.0f);

            static int status_notch[2] = { -1, -1 };
            static int status_detents[2] = { 0, 0 };
            int m0_notch = stable_notch_index(
                m0_deg, m0_det, &status_notch[0], &status_detents[0]);
            int m1_notch = stable_notch_index(
                m1_deg, m1_det, &status_notch[1], &status_detents[1]);

            /* ── M0→M1 cascade (couples user notches 1:1) ── */
            bool cascade_changed;
            uint8_t m1_out = (uint8_t)m1_notch;
            motor_cascade_update((uint8_t)m0_notch, m1_out, m0_det, m1_det,
                                 &m1_out, &cascade_changed);

            float m0_velocity_rad_s = 0.0f, m1_velocity_rad_s = 0.0f;
            motor_control_get_motion_snapshot(0, NULL, &m0_velocity_rad_s);
            motor_control_get_motion_snapshot(1, NULL, &m1_velocity_rad_s);
            int32_t v0_scaled = (int32_t)lroundf(
                m0_velocity_rad_s * 18000.0f / (float)M_PI);
            int32_t v1_scaled = (int32_t)lroundf(
                m1_velocity_rad_s * 18000.0f / (float)M_PI);
            if (v0_scaled > INT16_MAX) v0_scaled = INT16_MAX;
            if (v0_scaled < INT16_MIN) v0_scaled = INT16_MIN;
            if (v1_scaled > INT16_MAX) v1_scaled = INT16_MAX;
            if (v1_scaled < INT16_MIN) v1_scaled = INT16_MIN;
            int16_t v0 = (int16_t)v0_scaled;
            int16_t v1 = (int16_t)v1_scaled;

            uint8_t payload[11] = {
                (uint8_t)(a0 >> 8), (uint8_t)(a0 & 0xFF),
                (uint8_t)(a1 >> 8), (uint8_t)(a1 & 0xFF),
                (uint8_t)current_octave,
                (uint8_t)m0_notch, (uint8_t)m1_notch,
                (uint8_t)((uint16_t)v0 >> 8), (uint8_t)v0,
                (uint8_t)((uint16_t)v1 >> 8), (uint8_t)v1,
            };
            if (uart_comm_b_status_enabled()) {
                uart_comm_b_send_command(CMD_MOTOR_STATUS, payload, sizeof(payload));
            }
        }

        /* ── Fast shaft telemetry (2 ms): absolute angle + rate ────────
         * The Turntable's scratch path consumes this instead of the 5 ms
         * status above, cutting the sampling lag to ~1 ms.  Absolute angles
         * make a lost frame harmless (see CMD_SHAFT_TELEMETRY), and sending
         * the FOC observer's own rate stops the consumer from differencing a
         * quantised angle and filtering the result twice. */
        static uint32_t s_last_shaft_ms = 0;
        if ((now_ms - s_last_shaft_ms) >= 2) {
            s_last_shaft_ms = now_ms;
            if (uart_comm_b_status_enabled()) {
                float m0_deg = a * 180.0f / (float)M_PI;
                if (m0_deg < 0.0f) m0_deg += 360.0f;
                /* Unclamped on purpose: this is the platter's true angle, not
                 * a knob jammed against an end of travel. */
                float m1_deg = motor_control_get_angle_deg(1);

                float r0 = 0.0f, r1 = 0.0f;
                motor_control_get_motion_snapshot(0, NULL, &r0);
                motor_control_get_motion_snapshot(1, NULL, &r1);
                int32_t r0x = (int32_t)lroundf(r0 * 1800.0f / (float)M_PI);
                int32_t r1x = (int32_t)lroundf(r1 * 1800.0f / (float)M_PI);
                if (r0x > INT16_MAX) r0x = INT16_MAX;
                if (r0x < INT16_MIN) r0x = INT16_MIN;
                if (r1x > INT16_MAX) r1x = INT16_MAX;
                if (r1x < INT16_MIN) r1x = INT16_MIN;

                uint16_t s0 = (uint16_t)(m0_deg * 100.0f + 0.5f);
                uint16_t s1 = (uint16_t)(m1_deg * 100.0f + 0.5f);
                uint8_t shaft[9] = {
                    0x03,                                   /* mask: M0 + M1 */
                    (uint8_t)(s0 >> 8), (uint8_t)(s0 & 0xFF),
                    (uint8_t)((uint16_t)r0x >> 8), (uint8_t)r0x,
                    (uint8_t)(s1 >> 8), (uint8_t)(s1 & 0xFF),
                    (uint8_t)((uint16_t)r1x >> 8), (uint8_t)r1x,
                };
                uart_comm_b_send_command(CMD_SHAFT_TELEMETRY, shaft,
                                         sizeof(shaft));
            }
        }

        /* ── Periodic magnet field check (every 1 s) ─── */
        static uint32_t s_last_mag_check_ms = 0;
        if ((now_ms - s_last_mag_check_ms) >= 1000) {
            s_last_mag_check_ms = now_ms;
            uint8_t m0_st = sensor0.getFieldStatus();
            bool m0_strong = sensor0.isMagTooStrong();
            bool m0_weak   = sensor0.isMagTooWeak();

            if (m0_strong || m0_weak) {
                ESP_LOGW(TAG, "MAG: M0 st=0x%02X%s%s", m0_st,
                         m0_strong ? " HIGH" : "",
                         m0_weak ? " LOW" : "");
            }
        }

        vTaskDelayUntil(&last_wake, period);
    }
}

/* ─────────────────────────────────────────────────────────────────
 *  Motor 1 task — detent, free-spin, end-stop and position control
 * ───────────────────────────────────────────────────────────────── */
static void motor1_disc_task(void *arg)
{
    SemaphoreHandle_t start_gate = (SemaphoreHandle_t)arg;
    xSemaphoreTake(start_gate, portMAX_DELAY);

    #define DISC_DAMPING  0.8f   /* V/(rad/s) — moderate flywheel friction */
    #define DISC_DEADBAND 0.6f   /* rad/s — below this, zero torque (silence) */

    bool sensor_faulted = false;
    bool motor_disabled = false;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1);
    uint32_t last_mag_check_ms = 0;

    for (;;) {
        if (motor_control_system_faulted()) {
            if (!motor_disabled) {
                motor_disabled = true;
                motor1.disable();
            }
            uart_comm_b_set_ready(false);
            vTaskDelayUntil(&last_wake, period);
            continue;
        }
        /* Factory electrical test: park so the driver can be driven with
         * static vectors from the diagnostic task. */
        if (motor_control_diag_hold_active(1)) {
            motor_control_diag_hold_ack(1);
            vTaskDelayUntil(&last_wake, period);
            continue;
        }
        motor1.loopFOC();
        if (!sensor1.isHealthy()) {
            if (!sensor_faulted) {
                sensor_faulted = true;
                ESP_LOGE(TAG, "M1 encoder unhealthy; disabling motor control");
                motor_control_latch_fault();
                uart_comm_b_set_ready(false);
            }
        }
        motor_control_process_commands(1);

        bool position_ran = motor_control_run_position(1);
        bool velocity_ran = !position_ran && motor_control_run_velocity(1);
        if (!position_ran && !velocity_ran) {
            float torque = 0.0f;
            float commanded_torque = 0.0f;
            motor_mode_t mode = motor_control_get_mode(1);
            if (motor_control_is_estopped(1) || mode == MOTOR_MODE_FREE_SPIN) {
                torque = 0.0f;
            } else if (motor_control_get_commanded_torque(1,
                                                          &commanded_torque)) {
                torque = commanded_torque;
            } else if (mode == MOTOR_MODE_DETENT) {
                /* User frame, like the M0 path: wheel direction and detent
                 * numbering are independent of the phase wiring. */
                const int8_t m1_user_sign = motor_control_user_sign(1);
                float raw_angle = motor1.shaft_angle;
                float angle     = raw_angle - s_angle_offset[1];
                float velocity  = motor1.shaft_velocity;

                float a = fmodf(motor_control_user_from_cal(1, angle),
                                2.0f * (float)M_PI);
                if (a >  (float)M_PI) a -= 2.0f * (float)M_PI;
                if (a < -(float)M_PI) a += 2.0f * (float)M_PI;

                /* Soft ends: past either limit the spring law takes over, so
                 * the knob cannot be pushed beyond the travel Board A asked
                 * for.  Inside them the normal detents apply. */
                float limit_torque = 0.0f;
                if (motor_control_limits_torque(1, a,
                                                (float)m1_user_sign * velocity,
                                                &limit_torque)) {
                    torque = (float)m1_user_sign * limit_torque;
                } else {
                    torque = (float)m1_user_sign * compute_detent_torque(
                        a, (float)m1_user_sign * velocity,
                        (int)motor_control_get_detents(1), 1,
                        DETENT_STYLE_AUTO, NULL, NULL);
                }
            } else if (mode == MOTOR_MODE_END_STOP) {
                float velocity = motor1.shaft_velocity;
                torque = fabsf(velocity) < DISC_DEADBAND
                    ? 0.0f : -DISC_DAMPING * velocity;
            }
            torque += motor_control_get_haptic_voltage(1);
            motor1.target = motor_control_apply_polarity(1, torque);
            motor1.move();
        }
        motor_control_publish_angle(1, motor1.shaft_angle);

        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        if ((now_ms - last_mag_check_ms) >= 1000) {
            last_mag_check_ms = now_ms;
            uint8_t status = sensor1.getFieldStatus();
            bool strong = sensor1.isMagTooStrong();
            bool weak = sensor1.isMagTooWeak();
            if (strong || weak) {
                ESP_LOGW(TAG, "MAG: M1 st=0x%02X%s%s", status,
                         strong ? " HIGH" : "", weak ? " LOW" : "");
            }
        }

        vTaskDelayUntil(&last_wake, period);
    }
}

#if MOTOR_BOOT_SPIN_TEST
/* ─────────────────────────────────────────────────────────────────
 *  Power-on self-rotation test
 *
 *  Drives both motors through the same native SimpleFOC velocity path
 *  the DJ decks use (MotionControlType::velocity + move(target)), so
 *  this exercises the real velocity controller rather than a
 *  test-only loop.
 *
 *  M0 is switched to FREE_SPIN for the duration: the detent spring is
 *  already bypassed while a velocity target is active, but the octave
 *  detector keys off MOTOR_MODE_DETENT and would otherwise emit
 *  spurious octave changes while the knob spins.
 * ───────────────────────────────────────────────────────────────── */
static void boot_spin_test_task(void *arg)
{
    (void)arg;
    const float velocity_rad_s =
        (float)MOTOR_BOOT_SPIN_CDEG_S * (float)M_PI / 18000.0f;

    /* Let READY/status settle so Board A still sees an ordinary boot. */
    vTaskDelay(pdMS_TO_TICKS(1000));

    motor_control_set_mode(0, MOTOR_MODE_FREE_SPIN);
    motor_control_set_mode(1, MOTOR_MODE_FREE_SPIN);
    vTaskDelay(pdMS_TO_TICKS(50));   /* let the mode change land */

    ESP_LOGW(TAG, "BOOT SPIN TEST: M0/M1 = %.2f rad/s (%d cdeg/s)",
             (double)velocity_rad_s, MOTOR_BOOT_SPIN_CDEG_S);
    motor_control_set_velocity(0, velocity_rad_s);
    motor_control_set_velocity(1, velocity_rad_s);

    /* Telemetry: measured velocity vs target, so a control hunt can be
     * told apart from a mechanical wobble.  Tune live over USB serial —
     * see the P/I/D/F/R/S/X Commander commands in app_main. */
    for (int i = 0; i < 20; ++i) {
        vTaskDelay(pdMS_TO_TICKS(500));
        float v0 = 0.0f, v1 = 0.0f;
        motor_control_get_motion_snapshot(0, NULL, &v0);
        motor_control_get_motion_snapshot(1, NULL, &v1);
        ESP_LOGW(TAG,
                 "SPIN %4.1fs  M0 %+5.2f (err %+5.2f)  M1 %+5.2f (err %+5.2f) rad/s",
                 (double)((i + 1) * 0.5f),
                 (double)v0, (double)(v0 - velocity_rad_s),
                 (double)v1, (double)(v1 - velocity_rad_s));
    }

#if MOTOR_BOOT_SPIN_MS > 0
    vTaskDelay(pdMS_TO_TICKS(MOTOR_BOOT_SPIN_MS));
    motor_control_set_velocity(0, 0.0f);
    motor_control_set_velocity(1, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(100));
    motor_control_set_mode(0, MOTOR_MODE_DETENT);  /* boot default */
    motor_control_set_mode(1, MOTOR_MODE_DETENT);
    ESP_LOGW(TAG, "BOOT SPIN TEST complete");
#endif

    vTaskDelete(NULL);
}
#endif /* MOTOR_BOOT_SPIN_TEST */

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

    /* Answer the web updater while the motors are still aligning. */
    s_updater_identify_active = true;
    s_updater_identify_stopped = false;
    xTaskCreate(updater_identify_task, "updater_id", 3072, NULL, 2, NULL);

    /* Prepare motor command ownership before runtime tasks. The UART is
     * intentionally started after blocking SimpleFOC alignment completes. */
    ESP_ERROR_CHECK(motor_control_init());
    motor_cascade_init();

    /* ─────────────────────────────────────────────────────
     *  Sensor 0 — MT6701QT SSI (SPI2: CLK=IO18, DO=IO19, CSN=IO21)
     * ───────────────────────────────────────────────────── */
    sensor0.init();

    /* ── Sensor 1 — MT6701QT SSI (SPI3: CLK=IO5,  DO=IO23, CSN=IO22)
     * ───────────────────────────────────────────────────── */
    sensor1.init();
    if (!sensor0.isReady() || !sensor1.isReady()) {
        ESP_LOGE(TAG, "Encoder initialization failed (M0=%d M1=%d)",
                 sensor0.isReady(), sensor1.isReady());
        return;
    }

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
    if (!driver0.init(0)) {
        ESP_LOGE(TAG, "M0 driver initialization failed");
        return;
    }

    /* ─────────────────────────────────────────────────────
     *  Driver 1 — MCPWM group 1 (pins 26, 27, 14)
     * ───────────────────────────────────────────────────── */
    driver1.voltage_power_supply = 5;
    driver1.voltage_limit = 4.5;
    if (!driver1.init(1)) {
        ESP_LOGE(TAG, "M1 driver initialization failed");
        driver0.disable();
        return;
    }

    /* ─────────────────────────────────────────────────────
     *  Motor 0 — Detent knob (voltage torque mode — LOCKED)
     *
     *  Voltage control is the correct choice for haptic
     *  detent feedback — and the only option: the INA181
     *  current-sense amplifiers are not fitted on this board,
     *  so current-based torque modes have no feedback to use.
     * ───────────────────────────────────────────────────── */
    motor0.linkSensor(&sensor0);
    motor0.linkDriver(&driver0);
    motor0.foc_modulation = FOCModulationType::SpaceVectorPWM;
    motor0.controller = MotionControlType::torque;
    motor0.torque_controller = TorqueControlType::voltage;
    motor0.voltage_limit = 4.5;
    motor0.voltage_sensor_align = 0.8;
    motor0.LPF_velocity.Tf = POSITION_VELOCITY_FILTER;

    motor1.linkSensor(&sensor1);
    motor1.linkDriver(&driver1);
    motor1.foc_modulation = FOCModulationType::SpaceVectorPWM;
    motor1.controller = MotionControlType::torque;
    motor1.torque_controller = TorqueControlType::voltage;
    motor1.voltage_limit = 4.5;
    motor1.voltage_sensor_align = 0.8;
    motor1.LPF_velocity.Tf = POSITION_VELOCITY_FILTER;

    /* ── Init both motors in parallel (separate sensors/PWM groups) ── */
    {
        SemaphoreHandle_t done_sem = xSemaphoreCreateCounting(2, 0);
        if (!done_sem) {
            ESP_LOGE(TAG, "Unable to create motor initialization semaphore");
            motor0.disable();
            motor1.disable();
            return;
        }

        struct motor_init_ctx {
            BLDCMotor *motor;
            SemaphoreHandle_t sem;
            int result;
        };
        motor_init_ctx ctx0 = { &motor0, done_sem, 0 };
        motor_init_ctx ctx1 = { &motor1, done_sem, 0 };

        auto init_task = [](void *arg) {
            motor_init_ctx *ctx = (motor_init_ctx *)arg;
            ctx->motor->init();
            ctx->result = ctx->motor->initFOC();
            ctx->motor->torque_controller = TorqueControlType::voltage;
            xSemaphoreGive(ctx->sem);
            vTaskDelete(NULL);
        };

        BaseType_t m0_task = xTaskCreatePinnedToCore(
            init_task, "m0_init", 4096, &ctx0, 6, NULL, 0);
        BaseType_t m1_task = xTaskCreatePinnedToCore(
            init_task, "m1_init", 4096, &ctx1, 6, NULL, 1);

        int tasks_started = (m0_task == pdPASS ? 1 : 0) +
                            (m1_task == pdPASS ? 1 : 0);
        if (tasks_started != 2) {
            ESP_LOGE(TAG, "Motor init task creation failed (M0=%d M1=%d)",
                     (int)m0_task, (int)m1_task);
        }

        for (int i = 0; i < tasks_started; i++) {
            xSemaphoreTake(done_sem, portMAX_DELAY);
        }
        vSemaphoreDelete(done_sem);

        if (tasks_started != 2 || !ctx0.result || !ctx1.result) {
            ESP_LOGE(TAG, "FOC initialization failed (M0=%d M1=%d)",
                     ctx0.result, ctx1.result);
            motor0.disable();
            motor1.disable();
            return;
        }
    }

    /* ── UART — inter-board command link
     *  RX=GPIO16 ← Board A TX/GPIO3; TX=GPIO4 → Board A RX/GPIO46.
     *  It starts here so every accepted E-stop is immediately actionable. */
    ESP_ERROR_CHECK(uart_comm_b_init(460800));
    uart_comm_b_set_ready(false);

    motor1.target = 0.0f;

    /* ── Zero-point calibration (per‑knob) ────────── */
    vTaskDelay(pdMS_TO_TICKS(500));  /* let the shaft settle */

    /* Try loading saved calibration from NVS */
    bool loaded = false;
    nvs_handle_t nvs_h;
    if (nvs_open(MOTOR_CAL_NVS_NAMESPACE, NVS_READONLY, &nvs_h) == ESP_OK) {
        int32_t m0_raw, m1_raw, s0_raw, s1_raw;
        motor_calibration_blob_t calibration = {};
        size_t calibration_size = sizeof(calibration);
        if (nvs_get_blob(nvs_h, MOTOR_CAL_NVS_BLOB_KEY, &calibration,
                         &calibration_size) == ESP_OK &&
            calibration_size == sizeof(calibration) &&
            calibration.version == MOTOR_CAL_NVS_VERSION &&
            isfinite(calibration.offset[0]) &&
            isfinite(calibration.offset[1])) {
            s_angle_offset[0] = calibration.offset[0];
            s_angle_offset[1] = calibration.offset[1];
            loaded = true;
        } else if (nvs_get_i32(nvs_h, "offset_m0", &m0_raw) == ESP_OK &&
                   nvs_get_i32(nvs_h, "offset_m1", &m1_raw) == ESP_OK) {
            /* Backward-compatible migration path for existing devices. */
            memcpy(&s_angle_offset[0], &m0_raw, sizeof(m0_raw));
            memcpy(&s_angle_offset[1], &m1_raw, sizeof(m1_raw));
            loaded = true;
        }
        if (loaded) {
            if (nvs_get_i32(nvs_h, "sensor_m0", &s0_raw) == ESP_OK &&
                nvs_get_i32(nvs_h, "sensor_m1", &s1_raw) == ESP_OK) {
                memcpy(&s_sensor_offset[0], &s0_raw, sizeof(s0_raw));
                memcpy(&s_sensor_offset[1], &s1_raw, sizeof(s1_raw));
            } else {
                s_sensor_offset[0] = sensor0.getSensorAngle();
                s_sensor_offset[1] = sensor1.getSensorAngle();
            }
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

    /* USB Commander is retained only for zero calibration. Motor objects
     * are otherwise owned exclusively by their 1 kHz tasks. */
    static Commander command = Commander(Serial);

    /* Web updater board identification (the leading 'm' is consumed by
     * Commander, so reconstruct the full "md7id? <token>" line). */
    command.add(
        'm', [](char *cmd) {
            char line[24];
            size_t length = 0;
            line[length++] = 'm';
            while (length + 1 < sizeof(line) &&
                   cmd[length - 1] != '\0' &&
                   cmd[length - 1] != '\n' &&
                   cmd[length - 1] != '\r') {
                line[length] = cmd[length - 1];
                length++;
            }
            updater_identify_reply(line, length);
        }, (char *)"updater identify");

    /* Zero‑point calibration — send 'Z' to lock current angle as center */
    command.add(
        'Z', [](char *) {
            motor_control_calibrate_zero();
        }, (char *)"calibrate zero");

    /* Bench probe — 'A' prints the frames the phase-wire detection works in:
     * raw sensor angle (physical), FOC angle, the user angle Board A sees,
     * the wiring direction and the user sign.  Handy when checking a swap:
     * with the reference wiring raw and user notches run opposite ways at the
     * same step size. */
    command.add(
        'A', [](char *) {
            for (uint8_t i = 0; i < 2; ++i) {
                BLDCMotor *motor = (i == 0) ? &motor0 : &motor1;
                float raw_deg = motor->sensor->getAngle() * 180.0f /
                                (float)M_PI;
                raw_deg = fmodf(raw_deg, 360.0f);
                if (raw_deg < 0.0f) raw_deg += 360.0f;
                float foc_deg = fmodf((motor->shaft_angle - s_angle_offset[i]) *
                                      180.0f / (float)M_PI, 360.0f);
                if (foc_deg < 0.0f) foc_deg += 360.0f;
                float v_user = 0.0f;
                motor_control_get_motion_snapshot(i, NULL, &v_user);
                printf("A: M%u dir=%d sign=%+d raw=%.2f foc_cal=%.2f user=%.2f "
                       "v_user=%+.2f det=%u\n",
                       (unsigned)i, (int)motor->sensor_direction,
                       (int)motor_control_user_sign(i), (double)raw_deg,
                       (double)foc_deg,
                       (double)motor_control_get_angle_deg(i),
                       (double)v_user,
                       (unsigned)motor_control_get_detents(i));
            }
        }, (char *)"probe frames (dir/raw/foc/user)");

#if MOTOR_BOOT_SPIN_TEST
    /* ── Velocity-loop bench tuning (applies to both motors) ──
     *   P <v>      PID_velocity.P
     *   I <v>      PID_velocity.I
     *   D <v>      PID_velocity.D
     *   F <sec>    LPF_velocity.Tf
     *   R <V/s>    PID_velocity.output_ramp
     *   S <rad/s>  spin target (0 = stop)
     *   X          stop the spin
     *  e.g.  I2   then   F0.02   then   P0.1  */
    command.add('P', [](char *cmd) {
        if (cmd[1] == '\0') return;
        float v = strtof(cmd + 1, NULL);
        for (uint8_t m = 0; m < 2; ++m)
            motor_control_set_velocity_gains(m, v, NAN, NAN, NAN, NAN);
    }, (char *)"velocity PID P (both motors)");
    command.add('I', [](char *cmd) {
        if (cmd[1] == '\0') return;
        float v = strtof(cmd + 1, NULL);
        for (uint8_t m = 0; m < 2; ++m)
            motor_control_set_velocity_gains(m, NAN, v, NAN, NAN, NAN);
    }, (char *)"velocity PID I (both motors)");
    command.add('D', [](char *cmd) {
        if (cmd[1] == '\0') return;
        float v = strtof(cmd + 1, NULL);
        for (uint8_t m = 0; m < 2; ++m)
            motor_control_set_velocity_gains(m, NAN, NAN, v, NAN, NAN);
    }, (char *)"velocity PID D (both motors)");
    command.add('F', [](char *cmd) {
        if (cmd[1] == '\0') return;
        float v = strtof(cmd + 1, NULL);
        for (uint8_t m = 0; m < 2; ++m)
            motor_control_set_velocity_gains(m, NAN, NAN, NAN, v, NAN);
    }, (char *)"velocity LPF Tf seconds (both motors)");
    command.add('R', [](char *cmd) {
        if (cmd[1] == '\0') return;
        float v = strtof(cmd + 1, NULL);
        for (uint8_t m = 0; m < 2; ++m)
            motor_control_set_velocity_gains(m, NAN, NAN, NAN, NAN, v);
    }, (char *)"velocity output ramp V/s (both motors)");
    command.add('S', [](char *cmd) {
        if (cmd[1] == '\0') return;
        float v = strtof(cmd + 1, NULL);
        if (!isfinite(v)) return;
        motor_control_set_velocity(0, v);
        motor_control_set_velocity(1, v);
        ESP_LOGW(TAG, "Spin target %.2f rad/s on M0/M1", (double)v);
    }, (char *)"spin target rad/s (both motors)");
    command.add('X', [](char *) {
        motor_control_set_velocity(0, 0.0f);
        motor_control_set_velocity(1, 0.0f);
        ESP_LOGW(TAG, "Spin stopped");
    }, (char *)"stop the spin test");
#endif

    SemaphoreHandle_t control_start_gate = xSemaphoreCreateCounting(2, 0);
    if (!control_start_gate) {
        ESP_LOGE(TAG, "Unable to create motor control start gate");
        motor0.disable();
        motor1.disable();
        return;
    }
    TaskHandle_t m0_control_handle = NULL;
    TaskHandle_t m1_control_handle = NULL;
    BaseType_t m0_control_task = xTaskCreatePinnedToCore(
        motor0_knob_task, "motor0_knob", 4096, control_start_gate, 5,
        &m0_control_handle, 0);
    BaseType_t m1_control_task = xTaskCreatePinnedToCore(
        motor1_disc_task, "motor1_disc", 4096, control_start_gate, 5,
        &m1_control_handle, 1);
    if (m0_control_task != pdPASS || m1_control_task != pdPASS) {
        ESP_LOGE(TAG, "Motor control task creation failed (M0=%d M1=%d)",
                 (int)m0_control_task, (int)m1_control_task);
        if (m0_control_handle) vTaskDelete(m0_control_handle);
        if (m1_control_handle) vTaskDelete(m1_control_handle);
        vSemaphoreDelete(control_start_gate);
        motor0.disable();
        motor1.disable();
        return;
    }
    xSemaphoreGive(control_start_gate);
    xSemaphoreGive(control_start_gate);

    /* ── Snap both motors to calibrated zero on startup ── */
    if (!motor_control_snap_to_zero_wait(0x03)) {
        ESP_LOGE(TAG, "Startup zero snap failed");
        motor_control_estop();
        return;
    }
    vSemaphoreDelete(control_start_gate);

    /* PONG/status now mean both FOC loops are running at calibrated zero. */
    uart_comm_b_set_ready(true);
    ESP_LOGI(TAG, "Board B motor control READY");

    /* ── Send initial octave (0) to Board A on startup ──── */
    {
        uint8_t init_oct = 0;
        uart_comm_b_send_command(CMD_OCTAVE_SHIFT, &init_oct, 1);
    }

#if MOTOR_BOOT_SPIN_TEST
    /* ── Bench self-rotation test ───────────────────────
     *  Runs at low priority so the 1 kHz motor tasks and the
     *  Commander keep running normally. */
    xTaskCreatePinnedToCore(boot_spin_test_task, "boot_spin", 3072, NULL, 4,
                            NULL, 0);
#endif

    /* Stop the boot-time handshake listener before Commander takes over. */
    s_updater_identify_active = false;
    for (int i = 0; i < 100 && !s_updater_identify_stopped; ++i) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    /* ── Main loop: handle serial commands ────────────── */
    for (;;) {
        command.run();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}