/*
 * motor_control_b.cpp — Board B Motor Control API Implementation
 *
 * Bridges uart_comm_b.cpp command handlers to the BLDCMotor/MT6701SSI
 * instances declared in main.cpp.  Uses simple global variable linkage
 * since all motor/sensor state is owned by main.cpp.
 */
#include "motor_control_b.h"
#include "mt6701_ssi.h"
#include "esp_simplefoc.h"
#include "esp_log.h"
#include <math.h>

static const char *TAG = "MOTOR_CTRL";

/* ── Extern references to main.cpp globals (C++ linkage) ── */
extern BLDCMotor  motor0;
extern BLDCMotor  motor1;
extern MT6701SSI  sensor0;
extern MT6701SSI  sensor1;

/* ── Extern reference to main.cpp zero-point calibration ── */
extern float s_angle_offset;

/* ── Per-motor mode state ────────────────────────── */
static motor_mode_t s_mode[2] = {
    MOTOR_MODE_DETENT,     /* motor 0: default detent knob */
    MOTOR_MODE_FREE_SPIN   /* motor 1: default free-spin disc */
};
uint8_t      s_detents[2] = { 5, 5 };  /* default detent count (extern for haptic loop) */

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
        m->controller = MotionControlType::angle;
        ESP_LOGI(TAG, "Motor %u → SPRING_RETURN (angle control)", motor_idx);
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
 *  Detent configuration
 * ───────────────────────────────────────────────── */
void motor_control_set_detents(uint8_t motor_idx, uint8_t detents)
{
    if (motor_idx > 1 || detents < 1 || detents > 32) return;
    s_detents[motor_idx] = detents;
    ESP_LOGI(TAG, "Motor %u detents: %u", motor_idx, detents);
}

/* ─────────────────────────────────────────────────
 *  Angle readback
 * ───────────────────────────────────────────────── */
float motor_control_get_angle_deg(uint8_t motor_idx)
{
    if (motor_idx > 1) return 0.0f;

    BLDCMotor *m = (motor_idx == 0) ? &motor0 : &motor1;
    float angle_rad = m->shaft_angle;

    /* Apply calibration offset for motor 0 */
    if (motor_idx == 0) {
        angle_rad -= s_angle_offset;
    }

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
 *  Emergency stop
 * ───────────────────────────────────────────────── */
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
