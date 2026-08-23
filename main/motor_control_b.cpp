/*
 * motor_control_b.cpp — Board B Motor Control API Implementation
 *
 * Bridges uart_comm_b.cpp command handlers to the BLDCMotor/MT6701SSI
 * instances declared in main.cpp.  Uses simple global variable linkage
 * since all motor/sensor state is owned by main.cpp.
 */
#include "motor_control_b.h"
#include "hw/mt6701_ssi.h"
#include "esp_simplefoc.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs.h"
#include <math.h>
#include <stdint.h>

static const char *TAG = "MOTOR_CTRL";

/* ── Extern references to main.cpp globals (C++ linkage) ── */
extern BLDCMotor  motor0;
extern BLDCMotor  motor1;
extern MT6701SSI  sensor0;
extern MT6701SSI  sensor1;

/* ── Extern reference to main.cpp zero-point calibration ── */
extern float s_angle_offset[2];

/* ── SET_ANGLE target state (replaces angle-control PID) ── */
extern bool  s_m0_auto_positioning;
extern float s_m0_auto_target_rad;

/* ── Spring-based position hold for both motors ── */
float s_spring_target_rad[2]    = { 0.0f, 0.0f };
bool  s_spring_target_active[2] = { false, false };

/* ── Per-motor mode state ────────────────────────── */
static motor_mode_t s_mode[2] = {
    MOTOR_MODE_DETENT,     /* motor 0: default detent knob */
    MOTOR_MODE_FREE_SPIN   /* motor 1: default free-spin disc */
};
uint16_t     s_detents[2] = { 5, 5 };  /* default detent count (extern for haptic loop) */

/* ─────────────────────────────────────────────────
 *  Motor mode switching
 * ───────────────────────────────────────────────── */
void motor_control_set_mode(uint8_t motor_idx, motor_mode_t mode)
{
    if (motor_idx > 1) {
        ESP_LOGW(TAG, "Invalid motor index: %u", motor_idx);
        return;
    }
    if (mode > MOTOR_MODE_END_STOP) {
        ESP_LOGW(TAG, "Invalid mode: %u", (unsigned)mode);
        return;
    }

    /* Mode change clears spring-target hold on that motor */
    s_spring_target_active[motor_idx] = false;
    if (motor_idx == 0) {
        extern bool s_m0_octave_frozen;
        s_m0_octave_frozen = false;
    }

    s_mode[motor_idx] = mode;
    BLDCMotor *m = (motor_idx == 0) ? &motor0 : &motor1;

    switch (mode) {
    case MOTOR_MODE_DETENT:
        m->controller = MotionControlType::torque;
        m->torque_controller = TorqueControlType::voltage;
        ESP_LOGI(TAG, "Motor %u → DETENT (voltage torque)", motor_idx);
        break;
    case MOTOR_MODE_FREE_SPIN:
        m->controller = MotionControlType::torque;
        m->torque_controller = TorqueControlType::voltage;
        m->target = 0.0f;  /* zero torque = free spin */
        ESP_LOGI(TAG, "Motor %u → FREE_SPIN (zero torque)", motor_idx);
        break;
    case MOTOR_MODE_SPRING_RETURN:
        m->controller = MotionControlType::torque;
        m->torque_controller = TorqueControlType::voltage;
        ESP_LOGI(TAG, "Motor %u → SPRING_RETURN (torque control)", motor_idx);
        break;
    case MOTOR_MODE_END_STOP:
        m->controller = MotionControlType::torque;
        m->torque_controller = TorqueControlType::voltage;
        ESP_LOGI(TAG, "Motor %u → END_STOP (torque limit)", motor_idx);
        break;
    }
}

motor_mode_t motor_control_get_mode(uint8_t motor_idx)
{
    if (motor_idx > 1) return MOTOR_MODE_FREE_SPIN;
    return s_mode[motor_idx];
}

/* ─────────────────────────────────────────────────
 *  Torque control
 * ───────────────────────────────────────────────── */
void motor_control_set_torque(uint8_t motor_idx, int8_t torque_pct)
{
    if (motor_idx > 1) return;

    BLDCMotor *m = (motor_idx == 0) ? &motor0 : &motor1;

    /* Convert -100..+100 → voltage -4.5..+4.5 */
    float voltage = (float)torque_pct * 0.045f;
    m->controller = MotionControlType::torque;
    m->torque_controller = TorqueControlType::voltage;
    m->target = voltage;

    ESP_LOGI(TAG, "Motor %u torque: %d%% → %.2f V", motor_idx, torque_pct,
             (double)voltage);
}

/* ─────────────────────────────────────────────────
 *  Haptic pulse (one-shot, self-clearing)
 * ───────────────────────────────────────────────── */
static int64_t s_haptic_pulse_until[2] = {0, 0};
static float   s_haptic_pulse_voltage[2] = {0.0f, 0.0f};

void motor_control_haptic_pulse(uint8_t motor_idx, int8_t strength)
{
    if (motor_idx > 1) return;
    /* Schedule a 15ms torque blip — main loop applies & clears */
    s_haptic_pulse_voltage[motor_idx] = (float)strength * 0.045f;
    s_haptic_pulse_until[motor_idx] = esp_timer_get_time() + 15000;  /* 15ms */
}

float motor_control_get_haptic_voltage(uint8_t motor_idx)
{
    if (motor_idx > 1) return 0.0f;
    if (esp_timer_get_time() > s_haptic_pulse_until[motor_idx]) {
        s_haptic_pulse_voltage[motor_idx] = 0.0f;
        return 0.0f;
    }
    return s_haptic_pulse_voltage[motor_idx];
}

/* ─────────────────────────────────────────────────
 *  Cascade nudge (torque flick → detent catches)
 * ───────────────────────────────────────────────── */
void motor_control_cascade_nudge(uint8_t motor_idx, int8_t direction, uint8_t strength)
{
    if (motor_idx > 1 || strength > 100) return;
    /* Torque impulse: strength% of max voltage for 50ms */
    float voltage = (float)direction * (float)strength / 100.0f * 4.5f;
    s_haptic_pulse_voltage[motor_idx] = voltage;
    s_haptic_pulse_until[motor_idx] = esp_timer_get_time() + 50000;  /* 50ms */
    ESP_LOGI(TAG, "Motor %u cascade nudge dir=%+d str=%u%%", motor_idx, direction, strength);
}

/* ─────────────────────────────────────────────────
 *  Detent configuration
 * ───────────────────────────────────────────────── */
void motor_control_set_detents(uint8_t motor_idx, uint16_t detents)
{
    if (motor_idx > 1 || detents < 1 || detents > 360) return;
    s_detents[motor_idx] = detents;

    ESP_LOGI(TAG, "Motor %u detents: %u", motor_idx, (unsigned)detents);
    ESP_LOGI("SFXDBG", "set_detents motor=%u det=%u LPF_Tf=%.4f",
             motor_idx, (unsigned)detents, (double)motor0.LPF_velocity.Tf);
}

/* ─────────────────────────────────────────────────
 *  Target override (for cascade, bypasses detent)
 * ───────────────────────────────────────────────── */
static int64_t s_override_until[2] = {0, 0};
static float   s_override_angle[2] = {0.0f, 0.0f};

void motor_control_override_angle(uint8_t motor_idx, uint16_t centideg,
                                  uint32_t duration_ms)
{
    if (motor_idx > 1) return;
    s_override_angle[motor_idx] = (float)centideg / 100.0f;
    if (duration_ms == 0) {
        s_override_until[motor_idx] = INT64_MAX;  /* indefinite */
    } else {
        s_override_until[motor_idx] = esp_timer_get_time() + (int64_t)duration_ms * 1000;
    }
}

void motor_control_override_clear(uint8_t motor_idx)
{
    if (motor_idx > 1) return;
    s_override_until[motor_idx] = 0;
}

bool motor_control_override_is_active(uint8_t motor_idx)
{
    if (motor_idx > 1) return false;
    return esp_timer_get_time() < s_override_until[motor_idx];
}

float motor_control_get_override_angle(uint8_t motor_idx)
{
    if (motor_idx > 1) return 0.0f;
    return s_override_angle[motor_idx];
}

/* ─────────────────────────────────────────────────
 *  Angle readback
 * ───────────────────────────────────────────────── */
float motor_control_get_angle_deg(uint8_t motor_idx)
{
    if (motor_idx > 1) return 0.0f;

    BLDCMotor *m = (motor_idx == 0) ? &motor0 : &motor1;
    float angle_rad = m->shaft_angle;

    /* Apply calibration offset per motor */
    angle_rad -= s_angle_offset[motor_idx];

    float deg = angle_rad * 180.0f / (float)M_PI;
    /* Normalise to 0–360 */
    deg = fmodf(deg, 360.0f);
    if (deg < 0.0f) deg += 360.0f;
    return deg;
}

void motor_control_get_both_angles_deg(float *m0_deg, float *m1_deg)
{
    if (m0_deg) *m0_deg = motor_control_get_angle_deg(0);
    if (m1_deg) *m1_deg = motor_control_get_angle_deg(1);
}

/* ─────────────────────────────────────────────────
 *  Snap specified motor(s) to zero (shortest path)
 *  mask: 0x01=M0, 0x02=M1, 0x03=both
 * ───────────────────────────────────────────────── */
void motor_control_snap_to_zero(uint8_t mask)
{
    motor_mode_t prev_mode[2];
    prev_mode[0] = s_mode[0];
    prev_mode[1] = s_mode[1];

    BLDCMotor *motors[2] = { &motor0, &motor1 };
    float prev_angles[2] = {
        motor_control_get_angle_deg(0),
        motor_control_get_angle_deg(1)
    };

    for (int i = 0; i < 2; i++) {
        if (!(mask & (1 << i))) continue;  /* skip this motor */
        float raw    = motors[i]->shaft_angle;
        float offset = s_angle_offset[i];

        /* Current calibrated angle, normalised to [0, 2π) */
        float cal = raw - offset;
        cal = fmodf(cal, 2.0f * (float)M_PI);
        if (cal < 0.0f) cal += 2.0f * (float)M_PI;

        /* Nearest 72° detent centre in calibrated space */
        float step    = (2.0f * (float)M_PI) / (float)s_detents[i];
        float nearest = roundf(cal / step) * step;

        /* Shortest path from current shaft angle to that detent */
        float target_raw = nearest + offset;   /* convert back to shaft space */
        float raw_mod = fmodf(raw, 2.0f * (float)M_PI);
        if (raw_mod < 0.0f) raw_mod += 2.0f * (float)M_PI;
        float target_mod = fmodf(target_raw, 2.0f * (float)M_PI);
        if (target_mod < 0.0f) target_mod += 2.0f * (float)M_PI;
        float diff = target_mod - raw_mod;
        if (diff >  (float)M_PI) diff -= 2.0f * (float)M_PI;
        if (diff < -(float)M_PI) diff += 2.0f * (float)M_PI;

        /* Spring-target hold toward nearest detent at calibrated zero */
        s_spring_target_rad[i]    = nearest;  /* calibrated centre */
        s_spring_target_active[i] = true;
    }

    vTaskDelay(pdMS_TO_TICKS(800));

    /* Restore previous modes (only for snapped motors, but harmless for all) */
    for (int i = 0; i < 2; i++) {
        if (!(mask & (1 << i))) continue;
        switch (prev_mode[i]) {
        case MOTOR_MODE_DETENT:
            motors[i]->controller = MotionControlType::torque;
            motors[i]->torque_controller = TorqueControlType::voltage;
            break;
        case MOTOR_MODE_FREE_SPIN:
            motors[i]->controller = MotionControlType::torque;
            motors[i]->torque_controller = TorqueControlType::voltage;
            motors[i]->target = 0.0f;
            break;
        case MOTOR_MODE_SPRING_RETURN:
            motors[i]->controller = MotionControlType::torque;
            motors[i]->torque_controller = TorqueControlType::voltage;
            break;
        default:
            motors[i]->controller = MotionControlType::torque;
            motors[i]->torque_controller = TorqueControlType::voltage;
            break;
        }
        s_mode[i] = prev_mode[i];
    }
    ESP_LOGI(TAG, "Snap to zero mask=0x%02X: M0 %.2f°→0  M1 %.2f°→0",
             mask, (double)prev_angles[0], (double)prev_angles[1]);
}

/* ─────────────────────────────────────────────────
 *  Snap both motors to zero (legacy wrapper)
 * ───────────────────────────────────────────────── */
void motor_control_snap_both_to_zero(void)
{
    motor_control_snap_to_zero(0x03);
}

/* ─────────────────────────────────────────────────
 *  Calibration — save both motors' current positions as zero
 * ───────────────────────────────────────────────── */
void motor_control_calibrate_zero(void)
{
    /* Read current raw angles and normalise to [0, 2π) */
    float m0_raw = motor0.shaft_angle;
    float m1_raw = motor1.shaft_angle;
    s_angle_offset[0] = fmodf(m0_raw, 2.0f * (float)M_PI);
    if (s_angle_offset[0] < 0.0f) s_angle_offset[0] += 2.0f * (float)M_PI;
    s_angle_offset[1] = fmodf(m1_raw, 2.0f * (float)M_PI);
    if (s_angle_offset[1] < 0.0f) s_angle_offset[1] += 2.0f * (float)M_PI;

    ESP_LOGI(TAG, "=== CALIBRATION SAVE ===");
    ESP_LOGI(TAG, "  M0 raw=%.2f°  → norm offset=%.2f°",
             (double)(m0_raw * 180.0f / M_PI),
             (double)(s_angle_offset[0] * 180.0f / M_PI));
    ESP_LOGI(TAG, "  M1 raw=%.2f°  → norm offset=%.2f°",
             (double)(m1_raw * 180.0f / M_PI),
             (double)(s_angle_offset[1] * 180.0f / M_PI));

    /* Persist to NVS */
    nvs_handle_t nvs_h;
    if (nvs_open("motor_cal", NVS_READWRITE, &nvs_h) == ESP_OK) {
        int32_t m0_nvs = *(int32_t *)&s_angle_offset[0];
        int32_t m1_nvs = *(int32_t *)&s_angle_offset[1];
        nvs_set_i32(nvs_h, "offset_m0", m0_nvs);
        nvs_set_i32(nvs_h, "offset_m1", m1_nvs);
        nvs_commit(nvs_h);
        nvs_close(nvs_h);
        ESP_LOGI(TAG, "  → NVS: stored offsets [M0=%.4f, M1=%.4f] rad",
                 (double)s_angle_offset[0], (double)s_angle_offset[1]);
    }

    /* Snap both motors to the new zero (shortest path) */
    motor_control_snap_both_to_zero();

    /* Restore torque + detent mode (snap preserved modes, override for cal) */
    s_mode[0] = MOTOR_MODE_DETENT;
    s_mode[1] = MOTOR_MODE_DETENT;
    ESP_LOGI(TAG, "Calibrate: both motors at zero, DETENT restored");
}
void motor_control_estop(void)
{
    motor0.target = 0.0f;
    motor1.target = 0.0f;
    motor0.controller = MotionControlType::torque;
    motor1.controller = MotionControlType::torque;
    motor0.torque_controller = TorqueControlType::voltage;
    motor1.torque_controller = TorqueControlType::voltage;
    ESP_LOGW(TAG, "ESTOP: both motors zeroed");
}

/* ─────────────────────────────────────────────────
 *  Target angle positioning (for M0 auto-tracking)
 * ───────────────────────────────────────────────── */
void motor_control_set_target_angle(uint8_t motor_idx, uint16_t centidegrees)
{
    if (motor_idx > 1) return;

    BLDCMotor *m = (motor_idx == 0) ? &motor0 : &motor1;
    float target_deg = (float)centidegrees / 100.0f;
    float target_rad = target_deg * (float)M_PI / 180.0f;

    /* Shortest-path: compute the shortest angular distance in calibrated
     * (normalised) space, then apply to the raw shaft angle to preserve
     * the accumulated turn count.  Avoids the motor taking the long way
     * around the 0°/360° wrap. */
    float offset  = s_angle_offset[motor_idx];
    float cal_cur = m->shaft_angle - offset;            /* raw calibrated */
    cal_cur = fmodf(cal_cur, 2.0f * (float)M_PI);       /* normalise to [0, 2π) */
    if (cal_cur < 0.0f) cal_cur += 2.0f * (float)M_PI;

    float diff = target_rad - cal_cur;                  /* shortest arc */
    while (diff >  (float)M_PI) diff -= 2.0f * (float)M_PI;
    while (diff < -(float)M_PI) diff += 2.0f * (float)M_PI;

    m->target = m->shaft_angle + diff;   /* preserves turn count, shortest path */

    /* Store calibrated target for detent-spring hold (no angle PID) */
    m->controller = MotionControlType::torque;
    m->torque_controller = TorqueControlType::voltage;
    s_spring_target_rad[motor_idx]    = target_rad;
    s_spring_target_active[motor_idx] = true;

    /* Keep the error detector's reference in sync with the real target.
     * Without this, s_m0_auto_target_rad stays 0 and the detector sees a
     * large steady "error" at any non-zero note angle → false manual
     * override ~300ms later → Board A's M0 cycling stops. */
    if (motor_idx == 0) {
        s_m0_auto_target_rad = target_rad;
    }

    ESP_LOGD(TAG, "Motor %u → %.2f° (centideg=%u)", motor_idx,
             (double)target_deg, centidegrees);
}

/* ─────────────────────────────────────────────────
 *  Relative-angle move (direction-aware)
 * ───────────────────────────────────────────────── */
void motor_control_move_delta(uint8_t motor_idx, float delta_deg)
{
    if (motor_idx > 1) return;

    float delta_rad = delta_deg * (float)M_PI / 180.0f;

    /* Accumulate delta onto existing spring target */
    float cur = s_spring_target_active[motor_idx]
                ? s_spring_target_rad[motor_idx] : 0.0f;
    s_spring_target_rad[motor_idx]    = cur + delta_rad;
    s_spring_target_active[motor_idx] = true;
}

/* ─────────────────────────────────────────────────
 *  Release motor from angle-control → detent mode
 * ───────────────────────────────────────────────── */
void motor_control_release_to_detent(uint8_t motor_idx)
{
    if (motor_idx > 1) return;
    s_spring_target_active[motor_idx] = false;
    ESP_LOGI(TAG, "Motor %u released → detent mode ??", motor_idx);
}

/* ─────────────────────────────────────────────────
 *  Beat advance (deterministic one-detent step for looper beat sync)
 * ───────────────────────────────────────────────── */
static int64_t s_beat_hold_release_at[2] = {0, 0};

void motor_control_beat_advance(uint8_t motor_idx)
{
    if (motor_idx > 1 || s_detents[motor_idx] < 1) return;

    BLDCMotor *m = (motor_idx == 0) ? &motor0 : &motor1;
    float step   = (2.0f * (float)M_PI) / (float)s_detents[motor_idx];
    float offset = s_angle_offset[motor_idx];

    /* Current calibrated angle, normalised to [0, 2π) */
    float cal = fmodf(m->shaft_angle - offset, 2.0f * (float)M_PI);
    if (cal < 0.0f) cal += 2.0f * (float)M_PI;

    /* One notch ahead of the NEAREST centre.  (roundf, not floorf:
     * friction stops the disc a hair BEHIND the centre, and floorf
     * would then pick the centre it's already at — zero spring error,
     * zero movement.)  With roundf the target is always a full notch
     * ahead, so the spring-hold always pulls. */
    float k    = roundf(cal / step);
    float next = (k + 1.0f) * step;
    if (next >= 2.0f * (float)M_PI - 0.25f * step) next -= 2.0f * (float)M_PI;
    if (next < 0.0f) next += 2.0f * (float)M_PI;

    uint16_t centideg = (uint16_t)(next * 18000.0f / (float)M_PI);
    motor_control_set_target_angle(motor_idx, centideg);

    /* Kick to break stiction: the spring alone can stall on the heavier
     * DJ disc.  25% for 15ms is just enough to cross the midpoint — the
     * spring-hold (already armed) catches the disc at the next centre.
     * (45%×25ms overshot: disc bounded across the notch boundary and
     *  oscillated, firing duplicate/backward steps.) */
    s_haptic_pulse_voltage[motor_idx] = 0.25f * 4.5f;
    s_haptic_pulse_until[motor_idx]   = esp_timer_get_time() + 15000;

    /* Timed release: once the disc settles, restore normal detent feel
     * (needed for PAUSE/EDIT scrubbing).  During PLAY beats re-arm the
     * hold every beat (<=250ms < 300ms window), so it never releases. */
    s_beat_hold_release_at[motor_idx] = esp_timer_get_time() + 300000;
}

void motor_control_beat_hold_poll(void)
{
    int64_t now = esp_timer_get_time();
    for (int i = 0; i < 2; i++) {
        if (s_beat_hold_release_at[i] != 0 && now >= s_beat_hold_release_at[i]) {
            s_beat_hold_release_at[i] = 0;
            if (!motor_control_override_is_active(i)) {
                motor_control_release_to_detent(i);
            }
        }
    }
}
