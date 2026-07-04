/*
 * motor_cascade.cpp — M0↔M1 1:1 bidirectional coupling
 *
 * M0: 4 detents (90°)   M1: 16 detents (22.5°)
 * M0 1 detent → M1 1 detent, same direction
 * M1 1 detent → M0 1 detent, same direction
 */
#include "motor_cascade.h"
#include "motor_control_b.h"
#include "esp_log.h"

static const char *TAG = "CASCADE";

static bool s_active  = false;
static int  s_prev_m0 = -1;
static int  s_prev_m1 = -1;
static bool s_cascade_moved_m0 = false;  /* break feedback loop */
static bool s_cascade_moved_m1 = false;

void motor_cascade_init(void)
{
    s_active  = false;
    s_prev_m0 = -1;
    s_prev_m1 = -1;
    s_cascade_moved_m0 = false;
    s_cascade_moved_m1 = false;
}

void motor_cascade_set_active(bool active)
{
    s_active = active;
    if (active) {
        s_prev_m0 = -1;
        s_prev_m1 = -1;
        s_cascade_moved_m0 = false;
        s_cascade_moved_m1 = false;
    }
    ESP_LOGI(TAG, "Cascade %s", active ? "ON" : "OFF");
}

bool motor_cascade_is_active(void)
{
    return s_active;
}

void motor_cascade_update(uint8_t  m0_notch,
                          uint8_t  m1_notch,
                          int      m0_det,
                          int      m1_det,
                          uint8_t *out_m1_notch,
                          bool    *out_changed)
{
    *out_m1_notch = m1_notch;
    *out_changed  = false;

    if (!s_active) return;

    float m0_step = 360.0f / m0_det;  /* 90° */
    float m1_step = 360.0f / m1_det;  /* 22.5° */

    /* M0 turned? → move M1 1 step (skip if cascade moved M0) */
    if (s_prev_m0 >= 0 && m0_notch != (uint8_t)s_prev_m0) {
        if (s_cascade_moved_m0) {
            s_cascade_moved_m0 = false;
            motor_control_set_mode(0, MOTOR_MODE_DETENT);  /* release angle lock */
        } else {
            int dir;
            if ((s_prev_m0 == m0_det - 1 && m0_notch == 0))      dir = 1;
            else if ((s_prev_m0 == 0 && m0_notch == (uint8_t)(m0_det - 1))) dir = -1;
            else if (m0_notch > (uint8_t)s_prev_m0)              dir = 1;
            else                                                  dir = -1;
            int new_m1 = (int)m1_notch + dir;
            while (new_m1 < 0) new_m1 += m1_det;
            new_m1 %= m1_det;
            uint16_t angle = (uint16_t)((float)new_m1 * m1_step * 100.0f);
            motor_control_set_target_angle(1, angle);
            s_cascade_moved_m1 = true;
            ESP_LOGI(TAG, "M0→M1 step %d→%d  M1→%d°", s_prev_m0, m0_notch, new_m1 * (int)m1_step);
        }
    }

    /* M1 turned? → move M0 1 step (skip if cascade moved M1) */
    if (s_prev_m1 >= 0 && m1_notch != (uint8_t)s_prev_m1) {
        if (s_cascade_moved_m1) {
            s_cascade_moved_m1 = false;
            motor_control_set_mode(1, MOTOR_MODE_DETENT);  /* release angle lock */
        } else {
            int dir;
            if ((s_prev_m1 == m1_det - 1 && m1_notch == 0))      dir = 1;
            else if ((s_prev_m1 == 0 && m1_notch == (uint8_t)(m1_det - 1))) dir = -1;
            else if (m1_notch > (uint8_t)s_prev_m1)              dir = 1;
            else                                                  dir = -1;
            int new_m0 = (int)m0_notch + dir;
            while (new_m0 < 0) new_m0 += m0_det;
            new_m0 %= m0_det;
            uint16_t angle = (uint16_t)((float)new_m0 * m0_step * 100.0f);
            motor_control_set_target_angle(0, angle);
            s_cascade_moved_m0 = true;
            ESP_LOGI(TAG, "M1→M0 step %d→%d  M0→%d°", s_prev_m1, m1_notch, new_m0 * (int)m0_step);
        }
    }

    s_prev_m0 = m0_notch;
    s_prev_m1 = m1_notch;

    *out_m1_notch = m1_notch;
    *out_changed  = true;
}
