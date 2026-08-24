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
#include <atomic>

static const char *TAG = "CASCADE";

static std::atomic<bool> s_active{false};
static std::atomic<bool> s_reset_pending{false};
static int  s_prev_m0 = -1;
static int  s_prev_m1 = -1;
static bool s_cascade_moved_m0 = false;  /* break feedback loop */
static bool s_cascade_moved_m1 = false;
static int  s_cascade_target_m0 = -1;
static int  s_cascade_target_m1 = -1;

static int wrap_notch(int notch, int detents)
{
    while (notch < 0) notch += detents;
    return notch % detents;
}

static int signed_notch_delta(int from, int to, int detents)
{
    int delta = to - from;
    while (delta > detents / 2) delta -= detents;
    while (delta < -detents / 2) delta += detents;
    return delta;
}

static bool consume_expected_motion(int previous, int current, int detents,
                                    bool *cascade_moved, int *target,
                                    uint8_t motor_idx)
{
    if (!*cascade_moved || *target < 0) return false;

    int before = abs(signed_notch_delta(previous, *target, detents));
    int after = abs(signed_notch_delta(current, *target, detents));
    if (current == *target) {
        *cascade_moved = false;
        *target = -1;
        motor_control_set_mode(motor_idx, MOTOR_MODE_DETENT);
        return true;
    }
    if (after < before) return true;

    *cascade_moved = false;
    *target = -1;
    return false;
}

void motor_cascade_init(void)
{
    s_active.store(false, std::memory_order_release);
    s_reset_pending.store(false, std::memory_order_release);
    s_prev_m0 = -1;
    s_prev_m1 = -1;
    s_cascade_moved_m0 = false;
    s_cascade_moved_m1 = false;
    s_cascade_target_m0 = -1;
    s_cascade_target_m1 = -1;
}

void motor_cascade_set_active(bool active)
{
    s_active.store(active, std::memory_order_release);
    s_reset_pending.store(true, std::memory_order_release);
    ESP_LOGI(TAG, "Cascade %s", active ? "ON" : "OFF");
}

bool motor_cascade_is_active(void)
{
    return s_active.load(std::memory_order_acquire);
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

    if (s_reset_pending.exchange(false, std::memory_order_acq_rel)) {
        s_prev_m0 = -1;
        s_prev_m1 = -1;
        s_cascade_moved_m0 = false;
        s_cascade_moved_m1 = false;
        s_cascade_target_m0 = -1;
        s_cascade_target_m1 = -1;
    }
    if (!s_active.load(std::memory_order_acquire)) return;
    if (m0_det != 4 || m1_det != 16 ||
        motor_control_get_mode(0) != MOTOR_MODE_DETENT ||
        motor_control_get_mode(1) != MOTOR_MODE_DETENT) return;

    float m0_step = 360.0f / m0_det;  /* 90° */
    float m1_step = 360.0f / m1_det;  /* 22.5° */

    bool m0_changed = s_prev_m0 >= 0 && m0_notch != (uint8_t)s_prev_m0;
    bool m1_changed = s_prev_m1 >= 0 && m1_notch != (uint8_t)s_prev_m1;
    bool m0_source = m0_changed && !consume_expected_motion(
        s_prev_m0, m0_notch, m0_det, &s_cascade_moved_m0,
        &s_cascade_target_m0, 0);
    bool m1_source = m1_changed && !consume_expected_motion(
        s_prev_m1, m1_notch, m1_det, &s_cascade_moved_m1,
        &s_cascade_target_m1, 1);

    /* If both discs were genuinely moved in the same sample, do not make
     * them fight each other. Otherwise accumulate every modular source step
     * onto the destination's outstanding target. */
    if (m0_source && !m1_source) {
        int delta = signed_notch_delta(s_prev_m0, m0_notch, m0_det);
        int base = s_cascade_moved_m1 ? s_cascade_target_m1 : m1_notch;
        int new_m1 = wrap_notch(base + delta, m1_det);
        uint16_t angle = (uint16_t)((float)new_m1 * m1_step * 100.0f);
        if (motor_control_override_angle(1, angle, 0)) {
            s_cascade_moved_m1 = true;
            s_cascade_target_m1 = new_m1;
            ESP_LOGI(TAG, "M0→M1 delta=%d target=%d", delta, new_m1);
        }
    } else if (m1_source && !m0_source) {
        int delta = signed_notch_delta(s_prev_m1, m1_notch, m1_det);
        int base = s_cascade_moved_m0 ? s_cascade_target_m0 : m0_notch;
        int new_m0 = wrap_notch(base + delta, m0_det);
        uint16_t angle = (uint16_t)((float)new_m0 * m0_step * 100.0f);
        if (motor_control_override_angle(0, angle, 0)) {
            s_cascade_moved_m0 = true;
            s_cascade_target_m0 = new_m0;
            ESP_LOGI(TAG, "M1→M0 delta=%d target=%d", delta, new_m0);
        }
    }

    s_prev_m0 = m0_notch;
    s_prev_m1 = m1_notch;

    *out_m1_notch = m1_notch;
    *out_changed  = true;
}
